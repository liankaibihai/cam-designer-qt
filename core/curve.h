#pragma once

#include "core/types.h"
#include <vector>

namespace cam {

int extrapolation_order(int segments_num, int bezier_index, double power = 0.5);

std::vector<Vec2> generate_route_curve(
    const std::vector<Vec2>& control_points,
    int segments_num,
    int bezier_index,
    const Vec2& vc_unit);

std::vector<Vec2> resample_control_points(
    const std::vector<Vec2>& control_points,
    int target_count,
    const Vec2& vc_unit);

} // namespace cam
