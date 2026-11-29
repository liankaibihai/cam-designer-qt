#pragma once

#include "core/types.h"
#include <utility>
#include <vector>

namespace cam {

struct KinematicsOutput {
    std::vector<Vec2> rear_center;
    std::vector<Vec2> driving_wheel;
    std::vector<Vec2> driven_wheel;
    std::vector<Vec2> sensor_path;
    std::vector<double> steer_rad;
};

// Rear-center integration always feeds steering. The flag controls which
// additional wheel tracks are returned to callers that display them.
KinematicsOutput compute_vehicle_kinematics(
    const std::vector<Vec2>& front_route,
    const RouteParams& params,
    bool include_rear_and_driven_tracks = true);

double steer_to_push(double steer_rad, int car_type, double c);
double push_to_steer(double push_mm, int car_type, double c, bool clamp_sin = true);

std::pair<std::vector<double>, std::vector<double>> close_cam_push_curve(
    const std::vector<double>& cum_arc,
    const std::vector<double>& push,
    double i_total,
    double dh,
    int num_route_points);

std::vector<Vec2> compute_theoretical_cam_profile(
    const std::vector<double>& arc_closed,
    const std::vector<double>& push_closed,
    double base_diameter_d);

std::vector<Vec2> compute_inclined_follower_profile(
    const std::vector<Vec2>& theo_cam,
    const RouteParams& params);

std::vector<Vec2> compute_actual_cam_profile(
    const std::vector<Vec2>& theo_cam,
    const RouteParams& params);

} // namespace cam
