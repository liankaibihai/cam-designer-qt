#include "core/route_refinement.h"

#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"

#include <algorithm>
#include <bit>
#include <cmath>

namespace cam {
double route_total_turn(const std::vector<Vec2>& path) {
    double turn = 0.0;
    for (size_t i = 2; i < path.size(); ++i) {
        const Vec2 incoming = path[i - 1] - path[i - 2];
        const Vec2 outgoing = path[i] - path[i - 1];
        turn += std::abs(std::atan2(incoming.cross(outgoing), incoming.dot(outgoing)));
    }
    return turn;
}

namespace {
constexpr double kDistanceEpsilon = 1e-7; // millimetres, for geometric comparisons
constexpr std::array kShortcutStrengths{1.0, 0.5, 0.25, 0.125};

double median_distance(std::vector<double> distances) {
    std::sort(distances.begin(), distances.end());
    return 0.5 * (distances[(distances.size() - 1) / 2] + distances[distances.size() / 2]);
}

bool within_limits(const std::vector<double>& distances, const std::vector<double>& limits) {
    return distances.size() == limits.size() && std::equal(distances.begin(), distances.end(), limits.begin(),
        [](double d, double limit) { return d <= limit + kDistanceEpsilon; });
}

void tighten_limits(std::vector<double>& limits, const std::vector<double>& distances, double tolerance) {
    for (size_t i = 1; i + 1 < limits.size(); ++i)
        limits[i] = std::min(limits[i], std::max(distances[i], tolerance));
}

bool acceptable_cam(const ForwardResult& geometry, int crossings, double pressure_limit, bool repair) {
    return geometry.geometry_error.empty() && !geometry.cum_driving_arc_mm.empty() &&
           std::isfinite(geometry.max_pressure_angle_deg) && geometry.crossing_count <= crossings &&
           (repair || geometry.max_pressure_angle_deg <= pressure_limit + 1e-8);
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
    for (size_t i = 0; i < controls.size(); ++i) {
        const double s = arc[i * (arc.size() - 1) / (controls.size() - 1)];
        while (next + 1 < match.arc_positions.size() && s > match.arc_positions[next]) ++next;
        const double start = match.arc_positions[next - 1];
        const double t = std::clamp((s - start) / (match.arc_positions[next] - start), 0.0, 1.0);
        controls[i] = controls[i] + (corrections[next - 1] * (1.0 - t) + corrections[next] * t);
    }
    return true;
}

} // namespace

void RouteRefinement::fit_visits(std::vector<Vec2>& controls, bool repair) const {
    // A front-wheel correction also changes sensor orientation. Remeasure
    // after each pass and leave final acceptance to the full geometry check.
    auto targets = limits_;
    auto fine_targets = verification_ ? verification_->limits : std::vector<double>{};
    if (repair) {
        for (double& d : targets) d = std::min(d, checkpoint_tolerance_);
        for (double& d : fine_targets) d = std::min(d, verification_->tolerance);
    }
    for (int pass = 0; pass < 5; ++pass) {
        const bool coarse = correct_sensor_offsets(controls, params_, targets);
        const bool fine = verification_ && correct_sensor_offsets(controls, verification_->params, fine_targets);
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
    accepted_ = evaluate_candidate_with_retry(initial, params_, params_.i_total);
    const int fine_segments = std::min(2 * params_.segments_num, max_segments_for_controls(initial.size()));
    if (fine_segments > params_.segments_num) {
        auto fine_params = params_;
        fine_params.segments_num = fine_segments;
        fine_params.extrap_order = extrapolation_order(fine_segments, fine_params.bezier_index);
        const auto fine = evaluate_candidate_with_retry(initial, fine_params, accepted_.i_total_used);
        if (!fine.geometry_error.empty() || !ordered_matches(fine.cp_arc_positions) ||
            fine.cp_dists.size() != fine_params.active_checkpoints.size() || !std::isfinite(fine.max_pressure_angle_deg) ||
            !std::all_of(fine.cp_dists.begin(), fine.cp_dists.end(), [](double d) { return std::isfinite(d); })) return;
        if (fine.i_total_used > accepted_.i_total_used)
            accepted_ = evaluate_candidate_with_retry(initial, params_, fine.i_total_used);
        verification_ = VerificationGrid{std::move(fine_params), fine.cp_dists, median_distance(fine.cp_dists),
                                         fine.max_pressure_angle_deg, fine.crossing_count};
    }
    if (accepted_.geometry_error.empty() && accepted_.cp_dists.size() == params_.active_checkpoints.size() &&
        accepted_.cp_proj_points.size() == params_.active_checkpoints.size() && ordered_matches(accepted_.cp_arc_positions) &&
        std::all_of(accepted_.cp_dists.begin(), accepted_.cp_dists.end(), [](double d) { return std::isfinite(d); }) &&
        std::isfinite(accepted_.max_pressure_angle_deg) && !accepted_.cum_driving_arc_mm.empty()) {
        limits_ = accepted_.cp_dists;
        // Projects store no hit radius. Use the seed's median measured miss
        // as its working accuracy. Outliers get their own shrinking limits.
        checkpoint_tolerance_ = median_distance(limits_);
        turning_ = route_total_turn(accepted_.front_route);
        pressure_limit_ = accepted_.max_pressure_angle_deg;
        const size_t interior = initial.size() - 2;
        shortcut_cycle_ = interior * std::bit_width(interior) * kShortcutStrengths.size();
        // A coarse grid moves whole bends; finer grids can move the controls
        // near a tight visit independently. Bound the cost on large projects.
        const size_t finest = std::min(initial.size() - 1, size_t{96});
        const size_t middle = std::min(3 * limits_.size(), finest);
        for (size_t k : {middle, std::max(size_t{2}, middle / 2), std::min(2 * middle, finest), finest}) {
            if (std::find(resolutions_.begin(), resolutions_.end(), k) == resolutions_.end())
                resolutions_.push_back(k);
        }
    }
}

std::optional<ForwardResult> RouteRefinement::evaluate_move(const std::vector<Vec2>& proposal) const {
    double turn;
    bool improves_coverage;
    return evaluate(proposal, false, turn, improves_coverage);
}

std::optional<ForwardResult> RouteRefinement::evaluate(const std::vector<Vec2>& proposal, bool repair,
                                                        double& turn, bool& improves_coverage,
                                                        ForwardResult* verified) const {
    const auto front = generate_route_curve(proposal, params_.segments_num, params_.bezier_index, params_.vc_vec);
    if (front.size() < 2) return {};
    // A shortcut across a closed course can collapse it to almost zero travel.
    // Reject missed targets before constructing and intersecting its cam return.
    const auto motion = compute_vehicle_kinematics(front, params_, false);
    double length = 0.0;
    for (size_t i = 1; i < motion.driving_wheel.size(); ++i)
        length += (motion.driving_wheel[i] - motion.driving_wheel[i - 1]).norm();
    const bool shorter = length < accepted_.cum_driving_arc_mm.back() - kDistanceEpsilon;
    if (!repair && !shorter) return {};
    const auto match = match_checkpoints(motion.sensor_path, params_);
    if (!within_limits(match.dists, limits_) || !ordered_matches(match.arc_positions)) return {};
    // A straight seed can be too short to reach an off-axis target. Allow a
    // sensor-directed correction to add distance only for substantial progress
    // towards the outstanding target accuracy, with all hit limits enforced.
    const double excess = accepted_.max_cp_dist - checkpoint_tolerance_;
    const double worst = *std::max_element(match.dists.begin(), match.dists.end());
    improves_coverage = repair && excess > kDistanceEpsilon && worst - checkpoint_tolerance_ <= 0.5 * excess;
    turn = route_total_turn(front);
    if (!std::isfinite(turn) || (!improves_coverage && (!shorter || turn > turning_ + 1e-10))) return {};
    auto trial = evaluate_candidate_with_retry(proposal, params_, accepted_.i_total_used);
    if (!acceptable_cam(trial, accepted_.crossing_count, pressure_limit_, improves_coverage)) return {};
    // A roller contour can intersect between the search grid's samples.
    // Check survivors a second time at the actual candidate transmission ratio.
    if (verification_) {
        auto fine = evaluate_candidate_with_retry(proposal, verification_->params, trial.i_total_used);
        if (!acceptable_cam(fine, verification_->crossings, verification_->pressure_limit, improves_coverage) ||
            !ordered_matches(fine.cp_arc_positions) || !within_limits(fine.cp_dists, verification_->limits)) return {};
        if (fine.i_total_used > trial.i_total_used) {
            trial = evaluate_candidate_with_retry(proposal, params_, fine.i_total_used);
            if (!acceptable_cam(trial, accepted_.crossing_count, pressure_limit_, improves_coverage)) return {};
        }
        if (verified) *verified = std::move(fine);
    }
    return trial;
}

bool RouteRefinement::accept(const std::vector<Vec2>& proposal, bool repair, double max_length) {
    double turn;
    bool improves_coverage;
    ForwardResult verified;
    auto trial = evaluate(proposal, repair, turn, improves_coverage, &verified);
    if (!trial || (!improves_coverage && trial->cum_driving_arc_mm.back() > max_length)) return false;
    if (improves_coverage) pressure_limit_ = std::max(pressure_limit_, trial->max_pressure_angle_deg);
    tighten_limits(limits_, trial->cp_dists, checkpoint_tolerance_);
    if (verification_) {
        verification_->crossings = verified.crossing_count;
        tighten_limits(verification_->limits, verified.cp_dists, verification_->tolerance);
        if (improves_coverage)
            verification_->pressure_limit = std::max(verification_->pressure_limit, verified.max_pressure_angle_deg);
    }
    turning_ = turn;
    accepted_ = std::move(*trial);
    tried_resolutions_ = 0;
    return true;
}

bool RouteRefinement::completed_sweep(size_t unchanged_rounds) const {
    return tried_resolutions_ == resolutions_.size() && unchanged_rounds >= shortcut_cycle_;
}

std::vector<Vec2> RouteRefinement::choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                                          size_t round, bool try_shortcuts, double candidate_length,
                                          size_t unchanged_rounds, const std::atomic<bool>* cancel) {
    constexpr double no_limit = std::numeric_limits<double>::infinity();
    if (try_shortcuts) {
        // Finish a full shortcut cycle on the same polygon before switching
        // grids. Changing a productive search direction early can lead to a
        // different, longer local solution.
        if (unchanged_rounds >= shortcut_cycle_) expanded_search_ = true;
        const size_t grids = expanded_search_ ? resolutions_.size() : 1;
        if (round % (current.size() - 2) == 0 && tried_resolutions_ < grids) {
            const size_t knots = resolutions_[tried_resolutions_++];
            auto coupled = coupled_descent(current, candidate_length, knots, cancel);
            if (!coupled.empty()) return coupled;
            if (cancel && cancel->load(std::memory_order_relaxed)) return current;
        }
        // Once an unchanged polygon has seen every centre, width and strength,
        // this shortcut is a repeat. New grids above can still escape the stall.
        if (unchanged_rounds <= shortcut_cycle_) {
            if ((round - 1) % (current.size() - 2) == 0 &&
                accepted_.max_cp_dist > checkpoint_tolerance_ + kDistanceEpsilon) {
                auto recovery = current;
                fit_visits(recovery, true);
                if (recovery != current && accept(recovery, true, candidate_length)) return recovery;
            }
            auto shortcut = straighten(current, round);
            if (shortcut != current && accept(shortcut, false, candidate_length)) return shortcut;
        }
    }
    if (!candidate.empty() && candidate != current && accept(candidate, false, no_limit)) return candidate;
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
    if (proposal != controls) fit_visits(proposal, false);
    return proposal;
}

} // namespace cam
