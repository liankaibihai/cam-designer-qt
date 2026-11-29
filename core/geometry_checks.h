#pragma once

#include "core/types.h"
#include <mutex>
#include <utility>
#include <vector>

namespace cam {

struct SegmentProj {
    int seg_idx = 0;
    double t = 0.0;
    double dist_sq = 0.0;
    double arc_pos = 0.0;
    Vec2 proj_pt;
};

struct CheckpointMatchResult {
    std::vector<int> matched_indices;
    std::vector<double> dists;
    std::vector<double> dists_sq;
    std::vector<double> arc_positions;
    std::vector<Vec2> proj_points;
};

struct CheckpointMatchCache {
    std::mutex mutex;
    std::vector<Vec2> sensor_path;
    CheckpointMatchResult matches;
    double max_path_displacement = 0.0;
    bool read_only = false;
    double scan_fraction = 0.0;
    int scan_lookahead = 1;
};

double norm_energy(const std::vector<double>& values);
double norm_energy_from_squares(double sum_sq, size_t count);
double circumradius(const Vec2& p0, const Vec2& p1, const Vec2& p2);
// The last sample duplicates the first. Use one curvature sample per edge.
double closed_profile_curvature_energy(const std::vector<Vec2>& profile);
double point_to_line_dist(const Vec2& p, const Vec2& a, const Vec2& b);
double point_to_segment_dist(const Vec2& p, const Vec2& a, const Vec2& b);
SegmentProj project_point_to_segment(
    const Vec2& p, const Vec2& a, const Vec2& b, int seg_idx, double cum_arc_at_a);

std::pair<int, std::vector<int>> count_crossings_fast(
    const std::vector<Vec2>& profile,
    int segments_num);

std::pair<int, std::vector<int>> count_crossings_full(
    const std::vector<Vec2>& profile);

CheckpointMatchResult match_checkpoints(
    const std::vector<Vec2>& sensor_path,
    const RouteParams& params);

} // namespace cam
