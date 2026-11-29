#pragma once

#include "core/types.h"
#include <string>
#include <utility>
#include <vector>

namespace cam {

std::pair<std::vector<double>, std::vector<double>> reverse_cam_to_steer(
    const std::vector<Vec2>& cam_points,
    const RouteParams& params,
    const SimOptions& sim_opts = SimOptions{});

ReverseResult simulate_vehicle_icr(
    const std::vector<double>& thetas,
    const std::vector<double>& steers,
    const RouteParams& params,
    const Vec2& start_front = Vec2{0.0, 0.0},
    const SimOptions& sim_opts = SimOptions{});

ReverseAutoDenseResult run_reverse_simulation_auto_dense(
    const CamProject& project,
    const std::vector<double>* cached_theta = nullptr,
    const std::vector<double>* cached_steer = nullptr,
    const ForwardResult* initial_forward = nullptr);

ReverseAutoDenseResult replay_locked_reverse(
    const CamProject& project, const ReverseAutoDenseResult& locked);

const char* export_curve_name(int export_type);
const char* export_file_extension(const std::string& format);

std::pair<ForwardResult, int> prepare_export_contour(
    const std::vector<Vec2>& control_points,
    const RouteParams& params,
    int export_type);

std::vector<Vec2> extract_export_points(
    const ForwardResult& res,
    const CamProject& project,
    int export_type);

// Earlier core clients use 1 for controls, 7 for steering in degrees and 8 for push.
std::vector<Vec2> extract_export_points(
    const ForwardResult& res,
    const std::vector<Vec2>& control_points,
    int export_type);

std::string format_export_text(
    const std::vector<Vec2>& points,
    int export_type,
    const std::string& fmt);

} // namespace cam
