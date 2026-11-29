#include "core/route_refinement.h"

#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"

#include <algorithm>
#include <bit>
#include <cmath>

namespace cam {
namespace {

constexpr double kDistanceEpsilon = 1e-7; // millimetres, for geometric comparisons

double total_turn(const std::vector<Vec2>& path) {
    double turn = 0.0;
    for (size_t i = 2; i < path.size(); ++i) {
        const Vec2 incoming = path[i - 1] - path[i - 2];
        const Vec2 outgoing = path[i] - path[i - 1];
        turn += std::abs(std::atan2(incoming.cross(outgoing), incoming.dot(outgoing)));
    }
    return turn;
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

void fit_sensor_visits(std::vector<Vec2>& controls, const RouteParams& params, const std::vector<double>& limits) {
    // A front-wheel correction also changes sensor orientation. Remeasure
    // after each pass and leave final acceptance to the full geometry check.
    for (int pass = 0; pass < 5; ++pass) {
        if (!correct_sensor_offsets(controls, params, limits)) break;
    }
}

} // namespace

int short_route_segments(int requested, size_t controls) {
    return std::clamp(std::max(50, requested), 3, std::min(80, max_segments_for_controls(controls)));
}

RouteRefinement::RouteRefinement(RouteParams params, const std::vector<Vec2>& initial)
    : params_(std::move(params)) {
    // Match on the sensor segments in visit order. A fixed density also makes
    // distances before and after a training sampling change comparable.
    params_.segments_num = short_route_segments(params_.segments_num, initial.size());
    params_.extrap_order = extrapolation_order(params_.segments_num, params_.bezier_index);
    params_.cp_match_mode = 2;
    params_.cp_match_cache.reset();
    params_.compute_full_metrics = true;
    accepted_ = evaluate_candidate_with_retry(initial, params_, params_.i_total);
    if (accepted_.geometry_error.empty() && accepted_.cp_dists.size() == params_.active_checkpoints.size() &&
        ordered_matches(accepted_.cp_arc_positions) &&
        std::all_of(accepted_.cp_dists.begin(), accepted_.cp_dists.end(), [](double d) { return std::isfinite(d); }) &&
        std::isfinite(accepted_.max_pressure_angle_deg) && !accepted_.cum_driving_arc_mm.empty()) {
        limits_ = accepted_.cp_dists;
        // Projects store no hit radius. Use the seed's median measured miss
        // as its working accuracy. Outliers get their own shrinking limits.
        auto errors = limits_;
        std::sort(errors.begin(), errors.end());
        checkpoint_tolerance_ = 0.5 * (errors[(errors.size() - 1) / 2] + errors[errors.size() / 2]);
        turning_ = total_turn(accepted_.front_route);
        pressure_limit_ = accepted_.max_pressure_angle_deg;
    }
}

std::optional<ForwardResult> RouteRefinement::evaluate_move(const std::vector<Vec2>& proposal) const {
    double turn;
    bool improves_coverage;
    return evaluate(proposal, false, turn, improves_coverage);
}

std::optional<ForwardResult> RouteRefinement::evaluate(const std::vector<Vec2>& proposal, bool repair,
                                                        double& turn, bool& improves_coverage) const {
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
    if (match.dists.size() != limits_.size() || !ordered_matches(match.arc_positions)) return {};
    for (size_t i = 0; i < limits_.size(); ++i) {
        if (!(match.dists[i] <= limits_[i] + kDistanceEpsilon)) return {};
    }
    // A straight seed can be too short to reach an off-axis target. Allow a
    // sensor-directed correction to add distance only for substantial progress
    // towards the outstanding target accuracy, with all hit limits enforced.
    const double excess = accepted_.max_cp_dist - checkpoint_tolerance_;
    const double worst = *std::max_element(match.dists.begin(), match.dists.end());
    improves_coverage = repair && excess > kDistanceEpsilon && worst - checkpoint_tolerance_ <= 0.5 * excess;
    turn = total_turn(front);
    if (!std::isfinite(turn) || (!improves_coverage && (!shorter || turn > turning_ + 1e-10))) return {};
    auto trial = evaluate_candidate_with_retry(proposal, params_, accepted_.i_total_used);
    if (!trial.geometry_error.empty() || trial.cum_driving_arc_mm.empty() || !std::isfinite(trial.max_pressure_angle_deg) ||
        trial.crossing_count > accepted_.crossing_count ||
        (!improves_coverage && trial.max_pressure_angle_deg > pressure_limit_ + 1e-8)) return {};
    return trial;
}

bool RouteRefinement::accept(const std::vector<Vec2>& proposal, bool repair, double max_length) {
    double turn;
    bool improves_coverage;
    auto trial = evaluate(proposal, repair, turn, improves_coverage);
    if (!trial || (!improves_coverage && trial->cum_driving_arc_mm.back() > max_length)) return false;
    if (improves_coverage) pressure_limit_ = std::max(pressure_limit_, trial->max_pressure_angle_deg);
    for (size_t i = 1; i + 1 < limits_.size(); ++i)
        limits_[i] = std::min(limits_[i], std::max(trial->cp_dists[i], checkpoint_tolerance_));
    turning_ = turn;
    accepted_ = std::move(*trial);
    return true;
}

std::vector<Vec2> RouteRefinement::choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                                          size_t round, bool try_shortcuts, double candidate_length) {
    constexpr double no_limit = std::numeric_limits<double>::infinity();
    if (try_shortcuts) {
        if ((round - 1) % (current.size() - 2) == 0 &&
            accepted_.max_cp_dist > checkpoint_tolerance_ + kDistanceEpsilon) {
            auto recovery = current;
            auto targets = limits_;
            for (double& t : targets) t = std::min(t, checkpoint_tolerance_);
            fit_sensor_visits(recovery, params_, targets);
            if (recovery != current && accept(recovery, true, candidate_length)) return recovery;
        }
        auto shortcut = straighten(current, round);
        if (shortcut != current && accept(shortcut, false, candidate_length)) return shortcut;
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
    constexpr std::array strengths{1.0, 0.5, 0.25, 0.125};
    const double fraction = strengths[(sweep / widths) % strengths.size()];
    auto proposal = controls;
    for (size_t i = from + 1; i < to; ++i) {
        const double t = static_cast<double>(i - from) / static_cast<double>(to - from);
        const Vec2 chord = controls[from] * (1.0 - t) + controls[to] * t;
        proposal[i] = controls[i] + (chord - controls[i]) * fraction;
    }
    if (proposal != controls) fit_sensor_visits(proposal, params_, limits_);
    return proposal;
}

} // namespace cam
