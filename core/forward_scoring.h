#pragma once

#include "core/types.h"
#include <array>
#include <vector>

namespace cam {

struct RouteSteerMetrics {
    double curvature_max = 0.0;
    double curvature_rms = 0.0;
    double steer_value_sq = 0.0;
    double steer_d1_sq = 0.0;
    double steer_d2_sq = 0.0;
    double steer_d3_sq = 0.0;
    double steer_max_deg = 0.0;
    double steer_rms_deg = 0.0;
    double steer_d1_rms = 0.0;
    double steer_d2_rms = 0.0;
};

std::vector<double> central_diff(const std::vector<double>& values);

RouteSteerMetrics compute_route_and_steer_metrics(
    const std::vector<Vec2>& front_route,
    const std::vector<double>& steer_rad);

ForwardResult evaluate_forward(
    const std::vector<Vec2>& control_points,
    const RouteParams& params);

ForwardResult evaluate_forward_with_retry(
    const std::vector<Vec2>& control_points,
    const RouteParams& params,
    double i_total_override = 0.0);

// Retains full geometry and scoring terms. Front-route curvature statistics
// are only needed by the general forward result, separate from cam curvature.
ForwardResult evaluate_candidate_with_retry(
    const std::vector<Vec2>& control_points,
    const RouteParams& params,
    double shared_ratio);

ForwardResult evaluate_project_forward(CamProject& project);

GuardSummary compute_guard_summary(const ForwardResult& res);

double compute_penalty(
    const ForwardResult& res,
    const std::array<double, 12>& denom,
    const std::array<double, 12>& expo,
    double a_cp,
    double b_pow = 2.0);

} // namespace cam
