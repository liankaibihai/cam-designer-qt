#include "core/route_refinement.h"

#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"
#include "core/reverse_export.h"

#include <algorithm>
#include <bit>
#include <cmath>

namespace cam {
namespace {
double route_total_turn(const std::vector<Vec2>& path) {
    double turn = 0.0;
    for (size_t i = 2; i < path.size(); ++i) {
        const Vec2 incoming = path[i - 1] - path[i - 2];
        const Vec2 outgoing = path[i] - path[i - 1];
        turn += std::abs(std::atan2(incoming.cross(outgoing), incoming.dot(outgoing)));
    }
    return turn;
}

constexpr double kDistanceEpsilon = 1e-7; // millimetres, for geometric comparisons
constexpr std::array kShortcutStrengths{1.0, 0.5, 0.25, 0.125};

bool within_limits(const std::vector<double>& distances, const std::vector<double>& limits) {
    return distances.size() == limits.size() && std::equal(distances.begin(), distances.end(), limits.begin(),
        [](double d, double limit) { return std::isfinite(d) && std::isfinite(limit) && d <= limit + kDistanceEpsilon; });
}

VisitRank visit_rank(const ForwardResult& forward, const std::vector<double>& fine, const RouteTracking& tracking) {
    double worst = 0.0, squares = 0.0;
    size_t count = 0;
    for (const auto* group : {&forward.cp_dists, &fine, &tracking.visits}) {
        for (const double miss : *group) {
            worst = std::max(worst, miss);
            squares += miss * miss;
        }
        count += group->size();
    }
    return {worst, std::sqrt(squares / static_cast<double>(count)), forward.cum_driving_arc_mm.back()};
}

bool advances(const VisitRank& next, const VisitRank& current) {
    if (std::abs(next.worst_mm - current.worst_mm) > kDistanceEpsilon) return next.worst_mm < current.worst_mm;
    if (std::abs(next.rms_mm - current.rms_mm) > kDistanceEpsilon) return next.rms_mm < current.rms_mm;
    return next.travel_mm < current.travel_mm - kDistanceEpsilon;
}

bool ordered_matches(const std::vector<double>& positions) {
    if (positions.size() < 2 || !std::isfinite(positions.front())) return false;
    for (size_t i = 1; i < positions.size(); ++i) {
        if (!std::isfinite(positions[i]) || positions[i] <= positions[i - 1]) return false;
    }
    return true;
}

// Move the control polygon towards the target centres using the *sensor's*
// offset at each visit. Interpolating the corrections preserves straight legs.
bool correct_sensor_offsets(std::vector<Vec2>& controls, const RouteParams& params,
                            const std::vector<double>& limits) {
    const auto route = generate_route_curve(controls, params.segments_num, params.bezier_index, params.vc_vec);
    const auto motion = compute_vehicle_kinematics(route, params, false);
    if (motion.sensor_path.size() < 2) return false;
    const auto match = match_checkpoints(motion.sensor_path, params);
    if (match.dists.size() != limits.size() || !ordered_matches(match.arc_positions)) return false;

    std::vector<Vec2> corrections(limits.size());
    bool adjusted = false;
    for (size_t i = 0; i < limits.size(); ++i) {
        if (match.dists[i] > limits[i] + kDistanceEpsilon) {
            // Move just inside the allowed circle. Pulling a barely missed
            // target all the way to its centre can displace the next visit.
            const double fraction = 1.0 - 0.9 * limits[i] / match.dists[i];
            corrections[i] = (params.active_checkpoints[i] - match.proj_points[i]) * fraction;
            adjusted = true;
        }
    }
    if (!adjusted) return false;

    std::vector<double> arc(motion.sensor_path.size(), 0.0);
    for (size_t i = 1; i < arc.size(); ++i)
        arc[i] = arc[i - 1] + (motion.sensor_path[i] - motion.sensor_path[i - 1]).norm();
    size_t next = 1;
    for (size_t i = 1; i < controls.size(); ++i) {
        const double s = arc[i * (arc.size() - 1) / (controls.size() - 1)];
        while (next + 1 < match.arc_positions.size() && s > match.arc_positions[next]) ++next;
        const double start = match.arc_positions[next - 1];
        const double t = std::clamp((s - start) / (match.arc_positions[next] - start), 0.0, 1.0);
        controls[i] = controls[i] + (corrections[next - 1] * (1.0 - t) + corrections[next] * t);
    }
    return true;
}

} // namespace

RouteMeasures route_measures(const ForwardResult& g) {
    RouteMeasures values;
    if (g.steer_rad.empty() || g.cum_driving_arc_mm.empty()) {
        values.fill(std::numeric_limits<double>::infinity());
        return values;
    }
    auto out = std::copy(g.terms.begin(), g.terms.end(), values.begin());
    const auto [lowest, highest] = std::minmax_element(g.steer_rad.begin(), g.steer_rad.end());
    const auto other = std::array{
        std::max(0.0, *highest) * 180.0 / kPi, std::max(0.0, -*lowest) * 180.0 / kPi,
        g.max_pressure_angle_deg, route_total_turn(g.front_route), g.curvature_max, g.curvature_rms,
        g.driving_arc_max_mm, g.driving_arc_rms_mm, compute_guard_summary(g).profile_radius_cv
    };
    static_assert(std::tuple_size_v<decltype(g.terms)> + other.size() == std::tuple_size_v<RouteMeasures>);
    std::copy(other.begin(), other.end(), out);
    return values;
}

RouteLimits::RouteLimits(const ForwardResult& seed)
    : visits(seed.cp_dists), measures(route_measures(seed)), ratio(seed.i_total_used) {}

bool RouteLimits::permits(const ForwardResult& g) const {
    if (!g.geometry_error.empty() || g.steer_rad.empty() || g.cum_driving_arc_mm.empty() ||
        g.i_total_used != ratio || !ordered_matches(g.cp_arc_positions) || !within_limits(g.cp_dists, visits))
        return false;
    const auto values = route_measures(g);
    return std::equal(values.begin(), values.end(), measures.begin(), [](double value, double limit) {
        // Allow rounding at the scale of the measurement, never an engineering tradeoff.
        const double rounding = 64.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(limit));
        return std::isfinite(value) && std::isfinite(limit) && value <= limit + rounding;
    });
}

void RouteLimits::tighten(const ForwardResult& g) {
    const auto values = route_measures(g);
    for (size_t k = 0; k < values.size(); ++k) measures[k] = std::min(measures[k], values[k]);
    for (size_t k = 0; k < visits.size(); ++k) visits[k] = std::min(visits[k], g.cp_dists[k]);
}

void RouteRefinement::fit_visits(std::vector<Vec2>& controls) const {
    // A front-wheel correction also changes sensor orientation. Remeasure
    // after each pass and leave final acceptance to the full geometry check.
    for (int pass = 0; pass < 5; ++pass) {
        const bool coarse = correct_sensor_offsets(controls, params_, limits_->visits);
        const bool fine = verification_ && correct_sensor_offsets(controls, verification_->params, verification_->limits.visits);
        if (!coarse && !fine) break;
    }
}

int short_route_segments(int requested, size_t controls) {
    return std::clamp(std::max(50, requested), 3, std::min(80, max_segments_for_controls(controls)));
}

RouteRefinement::RouteRefinement(RouteParams params, const std::vector<Vec2>& initial)
    : params_(std::move(params)) {
    if (initial.size() < 3) return;
    // Match on the sensor segments in visit order. A fixed density also makes
    // distances before and after a training sampling change comparable.
    params_.segments_num = short_route_segments(params_.segments_num, initial.size());
    params_.extrap_order = extrapolation_order(params_.segments_num, params_.bezier_index);
    params_.cp_match_mode = 2;
    params_.cp_match_cache.reset();
    params_.compute_full_metrics = true;
    auto seed_limits = [&](const ForwardResult& seed) -> std::optional<RouteLimits> {
        if (!seed.geometry_error.empty() || seed.steer_rad.empty() || seed.cum_driving_arc_mm.empty() ||
            seed.i_total_used != params_.i_total ||
            seed.cp_dists.size() != params_.active_checkpoints.size() || !ordered_matches(seed.cp_arc_positions)) return {};
        RouteLimits limits(seed);
        return limits.permits(seed) ? std::optional{std::move(limits)} : std::nullopt;
    };
    accepted_ = evaluate_forward_with_retry(initial, params_, params_.i_total);
    const int fine_segments = std::min(2 * params_.segments_num, max_segments_for_controls(initial.size()));
    if (fine_segments > params_.segments_num) {
        auto fine_params = params_;
        fine_params.segments_num = fine_segments;
        fine_params.extrap_order = extrapolation_order(fine_segments, fine_params.bezier_index);
        const auto fine = evaluate_forward_with_retry(initial, fine_params, accepted_.i_total_used);
        auto fine_limits = seed_limits(fine);
        if (!fine_limits) return;
        verification_ = VerificationGrid{std::move(fine_params), std::move(*fine_limits)};
    }
    limits_ = seed_limits(accepted_);
    if (limits_) {
        const auto initial_tracking = dense_route_tracking(initial, params_, accepted_);
        if (!initial_tracking || !std::isfinite(initial_tracking->pressure_deg)) {
            limits_.reset();
            return;
        }
        tracking_limits_ = std::move(*initial_tracking);
        accepted_rank_ = visit_rank(accepted_, verification_ ? verification_->limits.visits : std::vector<double>{}, tracking_limits_);
        const size_t interior = initial.size() - 2;
        shortcut_cycle_ = interior * std::bit_width(interior) * kShortcutStrengths.size();
        // A coarse grid moves whole bends; finer grids can move the controls
        // near a tight visit independently. Bound the cost on large projects.
        const size_t finest = std::min(initial.size() - 1, size_t{96});
        const size_t middle = std::min(3 * limits_->visits.size(), finest);
        for (size_t k : {middle, std::max(size_t{2}, middle / 2), std::min(2 * middle, finest), finest}) {
            if (std::find(resolutions_.begin(), resolutions_.end(), k) == resolutions_.end())
                resolutions_.push_back(k);
        }
    }
}

std::optional<ForwardResult> RouteRefinement::evaluate_move(const std::vector<Vec2>& proposal, VisitRank& rank) const {
    if (!valid()) return {};
    return evaluate(proposal, rank, nullptr, nullptr);
}

std::optional<ForwardResult> RouteRefinement::evaluate(const std::vector<Vec2>& proposal, VisitRank& rank,
                                                       ForwardResult* verified, RouteTracking* tracking) const {
    // Reject a missed visit before constructing the roller envelope or reversing the cam.
    const auto front = generate_route_curve(proposal, params_.segments_num, params_.bezier_index, params_.vc_vec);
    const auto motion = compute_vehicle_kinematics(front, params_, false);
    const auto match = match_checkpoints(motion.sensor_path, params_);
    if (!within_limits(match.dists, limits_->visits) || !ordered_matches(match.arc_positions)) return {};
    auto trial = evaluate_forward_with_retry(proposal, params_, accepted_.i_total_used);
    if (!limits_->permits(trial)) return {};
    ForwardResult fine;
    if (verification_) {
        fine = evaluate_forward_with_retry(proposal, verification_->params, trial.i_total_used);
        if (!verification_->limits.permits(fine)) return {};
    }
    auto traced = dense_route_tracking(proposal, params_, trial);
    if (!traced || !within_limits(traced->visits, tracking_limits_.visits) ||
        traced->cam_crossings > tracking_limits_.cam_crossings || !(traced->pressure_deg <= tracking_limits_.pressure_deg + 1e-10) ||
        !(traced->closure_mm.first <= tracking_limits_.closure_mm.first + kDistanceEpsilon) ||
        !(traced->closure_mm.second <= tracking_limits_.closure_mm.second + kDistanceEpsilon)) return {};
    const auto next = visit_rank(trial, fine.cp_dists, *traced);
    if (!advances(next, accepted_rank_)) return {};
    rank = next;
    if (verified) *verified = std::move(fine);
    if (tracking) *tracking = std::move(*traced);
    return trial;
}

bool RouteRefinement::accept(const std::vector<Vec2>& proposal, VisitRank best_alternative) {
    ForwardResult verified;
    RouteTracking tracking;
    VisitRank rank;
    auto trial = evaluate(proposal, rank, &verified, &tracking);
    if (!trial || rank > best_alternative) return false;
    limits_->tighten(*trial);
    if (verification_) verification_->limits.tighten(verified);
    tracking_limits_.closure_mm.first = std::min(tracking_limits_.closure_mm.first, tracking.closure_mm.first);
    tracking_limits_.closure_mm.second = std::min(tracking_limits_.closure_mm.second, tracking.closure_mm.second);
    tracking_limits_.cam_crossings = tracking.cam_crossings;
    tracking_limits_.pressure_deg = std::min(tracking_limits_.pressure_deg, tracking.pressure_deg);
    for (size_t k = 0; k < tracking.visits.size(); ++k)
        tracking_limits_.visits[k] = std::min(tracking_limits_.visits[k], tracking.visits[k]);
    accepted_rank_ = rank;
    accepted_ = std::move(*trial);
    tried_resolutions_ = 0;
    return true;
}

bool RouteRefinement::completed_sweep(size_t unchanged_rounds) const {
    return tried_resolutions_ == resolutions_.size() && unchanged_rounds >= shortcut_cycle_;
}

std::vector<Vec2> RouteRefinement::choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                                          size_t round, bool try_shortcuts, VisitRank candidate_rank,
                                          size_t unchanged_rounds, TrainingWorkers* workers,
                                          const std::function<bool()>& interrupted,
                                          const std::function<void(int)>& on_joint_search) {
    if (!valid() || (interrupted && interrupted())) return current;
    if (try_shortcuts) {
        // Finish a full shortcut cycle on the same polygon before switching
        // grids. Changing a productive search direction early can lead to a
        // different, longer local solution.
        if (unchanged_rounds >= shortcut_cycle_) expanded_search_ = true;
        const size_t grids = expanded_search_ ? resolutions_.size() : 1;
        if (round % (current.size() - 2) == 0 && tried_resolutions_ < grids) {
            const size_t knots = resolutions_[tried_resolutions_++];
            if (on_joint_search) on_joint_search(static_cast<int>(round));
            auto coupled = coupled_descent(current, candidate_rank, knots, workers, interrupted);
            if (!coupled.empty()) return coupled;
            if (interrupted && interrupted()) return current;
        }
        // Once an unchanged polygon has seen every centre, width and strength,
        // this shortcut is a repeat. New grids above can still escape the stall.
        if (unchanged_rounds <= shortcut_cycle_) {
            if ((round - 1) % (current.size() - 2) == 0) {
                auto correction = current;
                auto targets = limits_->visits;
                for (double& miss : targets) miss *= 0.5;
                if (correct_sensor_offsets(correction, params_, targets) && accept(correction, candidate_rank))
                    return correction;
            }
            auto shortcut = straighten(current, round);
            if (shortcut != current && accept(shortcut, candidate_rank)) return shortcut;
        }
    }
    if (!candidate.empty() && candidate != current && accept(candidate, {})) return candidate;
    return current;
}

std::vector<Vec2> RouteRefinement::straighten(const std::vector<Vec2>& controls, size_t round) const {
    const size_t interior = controls.size() - 2;
    const size_t centre = 1 + (round - 1) % interior;
    const size_t sweep = (round - 1) / interior;
    const size_t widths = std::bit_width(interior);
    const size_t span = size_t{1} << (sweep % widths);
    const size_t from = round == 1 || centre <= span ? 0 : centre - span;
    const size_t to = round == 1 ? controls.size() - 1 : std::min(controls.size() - 1, centre + span);
    const double fraction = kShortcutStrengths[(sweep / widths) % kShortcutStrengths.size()];
    auto proposal = controls;
    for (size_t i = from + 1; i < to; ++i) {
        const double t = static_cast<double>(i - from) / static_cast<double>(to - from);
        const Vec2 chord = controls[from] * (1.0 - t) + controls[to] * t;
        proposal[i] = controls[i] + (chord - controls[i]) * fraction;
    }
    if (proposal != controls) fit_visits(proposal);
    return proposal;
}

} // namespace cam
