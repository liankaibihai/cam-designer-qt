#include "core/geometry_checks.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace cam {

namespace {

constexpr double kEpsZero = 1e-9;
constexpr double kEpsMono = 1e-10;
constexpr double kMinTwiceArea = 1e-18;
constexpr double kMaxRadius = std::numeric_limits<double>::infinity();

double radius_from_sides(double first_edge, double next_edge, double chord, double twice_area) {
    const double radius = (first_edge * next_edge * chord) / (2.0 * twice_area);
    return std::isfinite(radius) && radius > 0.0 ? radius : kMaxRadius;
}

bool segments_intersect_proper(const Vec2& a1, const Vec2& a2, const Vec2& b1, const Vec2& b2, double eps) {
    if (std::max(a1.x, a2.x) < std::min(b1.x, b2.x) - eps ||
        std::max(b1.x, b2.x) < std::min(a1.x, a2.x) - eps ||
        std::max(a1.y, a2.y) < std::min(b1.y, b2.y) - eps ||
        std::max(b1.y, b2.y) < std::min(a1.y, a2.y) - eps) {
        return false;
    }

    auto cross = [](const Vec2& o, const Vec2& u, const Vec2& v) {
        return (u.x - o.x) * (v.y - o.y) - (u.y - o.y) * (v.x - o.x);
    };
    double d1 = cross(a1, a2, b1);
    double d2 = cross(a1, a2, b2);
    double d3 = cross(b1, b2, a1);
    double d4 = cross(b1, b2, a2);
    if (((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) &&
        ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))) {
        return true;
    }

    auto on_seg = [eps](const Vec2& p, const Vec2& q, const Vec2& r) {
        return std::min(p.x, r.x) - eps <= q.x && q.x <= std::max(p.x, r.x) + eps &&
               std::min(p.y, r.y) - eps <= q.y && q.y <= std::max(p.y, r.y) + eps;
    };
    if (std::abs(d1) <= eps && on_seg(a1, b1, a2)) return true;
    if (std::abs(d2) <= eps && on_seg(a1, b2, a2)) return true;
    if (std::abs(d3) <= eps && on_seg(b1, a1, b2)) return true;
    if (std::abs(d4) <= eps && on_seg(b1, a2, b2)) return true;
    return false;
}

} // namespace

double norm_energy(const std::vector<double>& values) {
    double s2 = 0.0;
    for (double v : values) s2 += v * v;
    return norm_energy_from_squares(s2, values.size());
}

double norm_energy_from_squares(double sum_sq, size_t count) {
    if (count == 0) return std::numeric_limits<double>::quiet_NaN();
    const double samples = static_cast<double>(count);
    return std::sqrt(sum_sq / samples) * samples;
}

double circumradius(const Vec2& p0, const Vec2& p1, const Vec2& p2) {
    const Vec2 first_edge = p1 - p0;
    const Vec2 chord = p2 - p0;
    const double twice_area = std::abs(first_edge.cross(chord));
    if (twice_area < kMinTwiceArea) return kMaxRadius;
    return radius_from_sides(first_edge.norm(), (p2 - p1).norm(), chord.norm(), twice_area);
}

double closed_profile_curvature_energy(const std::vector<Vec2>& profile) {
    if (profile.size() < 4) return std::numeric_limits<double>::quiet_NaN();
    const size_t edges = profile.size() - 1;
    Vec2 edge = profile[1] - profile[0];
    double edge_length = edge.norm();
    double sum_sq = 0.0;
    for (size_t i = 0; i < edges; ++i) {
        const Vec2& next = i + 2 < profile.size() ? profile[i + 2] : profile[1];
        const Vec2 next_edge = next - profile[i + 1];
        const double next_length = next_edge.norm();
        const Vec2 chord = next - profile[i];
        const double twice_area = std::abs(edge.cross(chord));
        if (twice_area >= kMinTwiceArea) {
            const double curvature = 1.0 / radius_from_sides(edge_length, next_length, chord.norm(), twice_area);
            sum_sq += curvature * curvature;
        }
        // Consecutive triangles use the same edge and its already rounded length.
        edge = next_edge;
        edge_length = next_length;
    }
    return norm_energy_from_squares(sum_sq, edges);
}

double point_to_line_dist(const Vec2& p, const Vec2& a, const Vec2& b) {
    double ab_len = std::hypot(b.x - a.x, b.y - a.y);
    if (ab_len < 1e-7) return std::hypot(p.x - a.x, p.y - a.y);
    return std::abs((a.y - b.y) * p.x + (b.y - p.y) * a.x + b.x * (p.y - a.y)) / ab_len;
}

double point_to_segment_dist(const Vec2& p, const Vec2& a, const Vec2& b) {
    double dx = b.x - a.x, dy = b.y - a.y;
    double len2 = dx * dx + dy * dy;
    if (len2 < 1e-14) return std::hypot(p.x - a.x, p.y - a.y);
    double t = std::max(0.0, std::min(1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2));
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

SegmentProj project_point_to_segment(
    const Vec2& p, const Vec2& a, const Vec2& b, int seg_idx, double cum_arc_at_a) {
    double dx = b.x - a.x, dy = b.y - a.y;
    double len2 = dx * dx + dy * dy;
    double scale_ref = std::max({1.0, a.x * a.x + a.y * a.y, b.x * b.x + b.y * b.y});
    double t = (len2 <= scale_ref * 1e-14)
        ? 0.0
        : std::max(0.0, std::min(1.0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2));
    double px = a.x + t * dx;
    double py = a.y + t * dy;
    double rx = p.x - px;
    double ry = p.y - py;
    double seg_len = std::sqrt(std::max(0.0, len2));
    return {seg_idx, t, rx * rx + ry * ry, cum_arc_at_a + t * seg_len, {px, py}};
}

std::pair<int, std::vector<int>> count_crossings_fast(
    const std::vector<Vec2>& profile,
    int segments_num) {
    size_t n = profile.size();
    std::vector<int> flags(n, 0);
    if (n < 2) return {0, flags};

    std::vector<double> angles(n, 0.0);
    std::vector<uint8_t> neg(n, 0);
    for (size_t i = 0; i < n; ++i) {
        double r = profile[i].norm();
        if (r >= 1e-10) {
            double cos_v = std::max(-1.0, std::min(1.0, profile[i].x / r));
            double a = std::acos(cos_v);
            if (profile[i].y < 0.0) a = -a;
            angles[i] = a;
            neg[i] = (a < 0.0) ? 1 : 0;
        }
    }
    for (int i = 0; i < std::max(0, segments_num) && static_cast<size_t>(i) < n; ++i) {
        neg[i] = 0;
    }
    for (size_t i = 0; i < n; ++i) {
        if (neg[i]) angles[i] += 2.0 * kPi;
    }
    angles.back() = angles.front() + 2.0 * kPi;

    int sum = 0;
    for (size_t i = 0; i + 1 < n; ++i) {
        if (angles[i + 1] <= angles[i]) {
            if (!flags[i]) { flags[i] = 1; ++sum; }
            if (!flags[i + 1]) { flags[i + 1] = 1; ++sum; }
        }
    }
    return {sum, std::move(flags)};
}

std::pair<int, std::vector<int>> count_crossings_full(const std::vector<Vec2>& profile) {
    size_t n = profile.size();
    std::vector<int> flags(n, 0);
    if (n < 3) return {0, std::move(flags)};

    double theta_prev = std::atan2(profile[0].y, profile[0].x);
    bool monotonic = true;
    for (size_t i = 1; i < n; ++i) {
        double th = std::atan2(profile[i].y, profile[i].x);
        while (th < theta_prev - kPi) th += 2.0 * kPi;
        while (th > theta_prev + kPi) th -= 2.0 * kPi;
        if (th < theta_prev - kEpsMono) {
            monotonic = false;
            break;
        }
        theta_prev = th;
    }
    if (monotonic) return {0, std::move(flags)};

    if (n > 20000) {
        int cnt = 0;
        double th_prev = std::atan2(profile[0].y, profile[0].x);
        for (size_t i = 1; i < n; ++i) {
            double th = std::atan2(profile[i].y, profile[i].x);
            while (th < th_prev - kPi) th += 2.0 * kPi;
            while (th > th_prev + kPi) th -= 2.0 * kPi;
            if (th < th_prev - kEpsZero) {
                ++cnt;
                flags[i - 1] = 1;
            }
            th_prev = th;
        }
        return {cnt, std::move(flags)};
    }

    size_t m = n - 1;
    double min_x = profile[0].x, max_x = profile[0].x;
    double min_y = profile[0].y, max_y = profile[0].y;
    for (size_t i = 1; i < n; ++i) {
        min_x = std::min(min_x, profile[i].x);
        max_x = std::max(max_x, profile[i].x);
        min_y = std::min(min_y, profile[i].y);
        max_y = std::max(max_y, profile[i].y);
    }
    double span = std::max(max_x - min_x, max_y - min_y);
    double eps = std::max(kEpsZero, span * kEpsZero);
    int cross_pairs = 0;
    auto check_pair = [&](size_t i, size_t j) {
        if (segments_intersect_proper(profile[i], profile[i + 1], profile[j], profile[j + 1], eps)) {
            ++cross_pairs;
            flags[i] = 1;
        }
    };

    if (m > 2048) {
        double len_sum = 0.0;
        for (size_t i = 0; i < m; ++i) {
            len_sum += (profile[i + 1] - profile[i]).norm();
        }
        double avg_len = len_sum / static_cast<double>(m);
        double cell_size = std::max({eps, span * 0.0078125, 2.0 * avg_len});

        std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
        grid.reserve(m * 2);
        std::vector<uint32_t> overflow_segs;

        for (size_t i = 0; i < m; ++i) {
            double x0 = std::min(profile[i].x, profile[i + 1].x);
            double x1 = std::max(profile[i].x, profile[i + 1].x);
            double y0 = std::min(profile[i].y, profile[i + 1].y);
            double y1 = std::max(profile[i].y, profile[i + 1].y);
            int64_t gx0 = static_cast<int64_t>(std::floor((x0 - min_x) / cell_size));
            int64_t gx1 = static_cast<int64_t>(std::floor((x1 - min_x) / cell_size));
            int64_t gy0 = static_cast<int64_t>(std::floor((y0 - min_y) / cell_size));
            int64_t gy1 = static_cast<int64_t>(std::floor((y1 - min_y) / cell_size));
            int64_t cells_x = (gx1 - gx0) + 1;
            int64_t cells_y = (gy1 - gy0) + 1;
            if (cells_x > 0 && cells_y > 0 && cells_x * cells_y < 0x1001) {
                for (int64_t gy = gy0; gy <= gy1; ++gy) {
                    for (int64_t gx = gx0; gx <= gx1; ++gx) {
                        uint64_t key = (static_cast<uint64_t>(gx) << 32) |
                                       static_cast<uint32_t>(static_cast<int32_t>(gy));
                        grid[key].push_back(static_cast<uint32_t>(i));
                    }
                }
            } else {
                overflow_segs.push_back(static_cast<uint32_t>(i));
            }
        }

        std::unordered_set<uint64_t> tested_pairs;
        tested_pairs.reserve(m * 4);
        auto try_pair = [&](size_t a, size_t b) {
            size_t i = std::min(a, b);
            size_t j = std::max(a, b);
            if (j <= i + 1 || (i == 0 && j == m - 1)) return;
            uint64_t pkey = (static_cast<uint64_t>(i) << 32) | static_cast<uint64_t>(j);
            if (tested_pairs.insert(pkey).second) {
                check_pair(i, j);
            }
        };

        for (const auto& kv : grid) {
            const auto& bucket = kv.second;
            for (size_t a = 0; a < bucket.size(); ++a) {
                for (size_t b = a + 1; b < bucket.size(); ++b) {
                    try_pair(bucket[a], bucket[b]);
                }
            }
        }
        for (uint32_t seg : overflow_segs) {
            for (size_t j = 0; j < m; ++j) {
                try_pair(seg, j);
            }
        }
        return {cross_pairs, std::move(flags)};
    }

    for (size_t i = 0; i < m; ++i) {
        size_t j_end = (i == 0) ? (m - 1) : m;
        for (size_t j = i + 2; j < j_end; ++j) {
            check_pair(i, j);
        }
    }
    return {cross_pairs, std::move(flags)};
}

CheckpointMatchResult match_checkpoints(
    const std::vector<Vec2>& sensor_path,
    const RouteParams& params) {
    CheckpointMatchResult res;
    const auto& cps = params.active_checkpoints;
    int m = static_cast<int>(cps.size());
    int n = static_cast<int>(sensor_path.size());
    if (m == 0 || n < 2) return res;

    std::vector<double> cum_arc(n, 0.0);
    for (int i = 1; i < n; ++i) {
        cum_arc[i] = cum_arc[i - 1] + (sensor_path[i] - sensor_path[i - 1]).norm();
    }

    const int last_seg = n - 2;
    const double length = cum_arc.back();
    const double eps = std::max(1e-9, length * 1e-6);
    res.matched_indices.assign(m, n - 1);
    res.matched_indices.front() = 0;
    res.dists.assign(m, std::numeric_limits<double>::infinity());
    res.dists_sq.assign(m, 0.0);
    res.arc_positions.assign(m, 0.0);
    res.proj_points.assign(m, sensor_path.front());
    res.dists_sq.front() = (cps.front() - sensor_path.front()).norm2();
    res.dists.front() = std::sqrt(res.dists_sq.front());
    if (m > 1) {
        res.dists.back() = (cps.back() - sensor_path.back()).norm();
        res.dists_sq.back() = (cps.back() - sensor_path.back()).norm2();
        res.arc_positions.back() = length;
        res.proj_points.back() = sensor_path.back();
    }
    auto project = [&](int k, int seg) {
        return project_point_to_segment(cps[k], sensor_path[seg], sensor_path[seg + 1], seg, cum_arc[seg]);
    };
    auto save = [&](int k, const SegmentProj& p) {
        res.matched_indices[k] = p.seg_idx;
        res.dists[k] = std::sqrt(p.dist_sq);
        res.dists_sq[k] = p.dist_sq;
        res.arc_positions[k] = p.arc_pos;
        res.proj_points[k] = p.proj_pt;
    };
    auto lower = [&](double arc) {
        return static_cast<int>(std::lower_bound(cum_arc.begin(), cum_arc.end(), arc) - cum_arc.begin());
    };
    auto search = [&](int k, int lo, int hi, double min_arc) {
        SegmentProj best;
        best.dist_sq = std::numeric_limits<double>::infinity();
        for (int s = lo; s <= hi; ++s) {
            auto p = project(k, s);
            if (min_arc < p.arc_pos && p.arc_pos < length - eps && p.dist_sq < best.dist_sq) best = p;
        }
        return best;
    };
    auto enrich = [&] {
        // The scan records the vertex and distance to its better adjacent edge.
        // The native projection arrays independently use the outgoing edge.
        for (int k = 1; k + 1 < m; ++k) {
            auto p = project(k, std::clamp(res.matched_indices[k], 0, last_seg));
            res.dists_sq[k] = p.dist_sq;
            res.arc_positions[k] = p.arc_pos;
            res.proj_points[k] = p.proj_pt;
        }
    };
    auto legacy = [&] {
        auto distance = params.cp_point_to_line_mode ? point_to_line_dist : point_to_segment_dist;
        int k = 1;
        for (int i = 2; i < n && k < m - 1; ++i) {
            if ((cps[k] - sensor_path[i-1]).norm() <= (cps[k] - sensor_path[i]).norm()) {
                res.dists[k] = std::min(distance(cps[k], sensor_path[i-2], sensor_path[i-1]),
                                        distance(cps[k], sensor_path[i], sensor_path[i-1]));
                res.matched_indices[k++] = i - 1;
            }
        }
        enrich();
        return k >= m - 1;
    };

    int mode = params.cp_match_mode;
    const auto& cache = params.cp_match_cache;
    std::unique_lock<std::mutex> cache_lock;
    bool cache_hit = false;
    if ((mode == 5 || mode == 6) && cache && n >= 3 && m >= 3) {
        cache_lock = std::unique_lock<std::mutex>(cache->mutex);
        const auto& old = cache->matches;
        cache_hit = cache->sensor_path.size() == sensor_path.size() &&
                    old.dists.size() == cps.size() && old.arc_positions.size() == cps.size();
        for (int i = 0; cache_hit && i < n; ++i) {
            cache_hit = (sensor_path[i] - cache->sensor_path[i]).norm() <= cache->max_path_displacement;
        }
        int prev = 0;
        double prev_arc = 0.0;
        for (int k = 1; cache_hit && k < m - 1; ++k) {
            int estimate = std::clamp(lower(old.arc_positions[k])-1, 1, last_seg);
            SegmentProj best = project(k, estimate);
            if (mode == 5) {
                if (!std::isfinite(old.arc_positions[k])) { cache_hit = false; break; }
                auto improves = [&](const SegmentProj& p) {
                    return p.dist_sq + 1e-12 * std::max({1.0, p.dist_sq, best.dist_sq}) < best.dist_sq;
                };
                const auto left = project(k, estimate-1);
                const auto right = project(k, std::min(last_seg, estimate+1));
                if (improves(left) || improves(right)) {
                    const double dl = std::min(left.dist_sq, project(k,std::max(0,estimate-2)).dist_sq);
                    const double dr = std::min(right.dist_sq, project(k,std::min(last_seg,estimate+2)).dist_sq);
                    const int direction = dl <= dr ? -1 : 1;
                    for (int step = 0; step < 12; ++step) {
                        const int s = best.seg_idx + direction;
                        if (s < 1 || s > last_seg) break;
                        auto p = project(k,s);
                        if (!improves(p) || p.arc_pos <= prev_arc+eps || p.arc_pos >= length-eps) break;
                        best = p;
                    }
                }
            } else {
                estimate = std::max(estimate, prev + 1);
                int start = prev + 1 + static_cast<int>(std::round((estimate-prev-1) *
                                            std::clamp(cache->scan_fraction, 0.0, 1.0)));
                const int end = std::min(n-1, estimate + std::max(1, cache->scan_lookahead));
                bool found = false;
                for (int i = start; i < end; ++i) {
                    if ((sensor_path[i] - cps[k]).norm2() <= (sensor_path[i+1] - cps[k]).norm2()) {
                        auto left = project(k, i-1);
                        auto right = project(k, i);
                        best = left.dist_sq <= right.dist_sq ? left : right;
                        found = true;
                        break;
                    }
                }
                if (!found) { cache_hit = false; break; }
            }
            cache_hit = (mode == 5 || best.seg_idx > prev) && prev_arc + eps < best.arc_pos && best.arc_pos < length - eps &&
                        best.dist_sq <= 1.5 * old.dists[k] * old.dists[k] +
                                            1e-12 * (mode == 5 ? std::max(1.0,best.dist_sq) : 1.0);
            prev = best.seg_idx;
            prev_arc = best.arc_pos;
        }
    }
    const bool use_scan = mode == 0 || mode == 4 || (mode == 3 && params.cp_point_to_line_mode) ||
        ((mode == 5 || mode == 6) && !cache_hit);
    // A route that keeps approaching a target may have no local distance minimum.
    // Match the whole sequence below in that case, including every unvisited target.
    if (use_scan && legacy()) {
        if (mode == 4 && n > 2) {
            int prev = 0;
            double prev_arc = 0.0;
            for (int k = 1; k < m - 1; ++k) {
                int seg = std::min(last_seg, res.matched_indices[k]);
                if (seg <= prev || res.arc_positions[k] <= prev_arc + eps) {
                    int lo = std::min(last_seg, std::max({1, prev, seg}));
                    auto p = search(k, lo, std::min(last_seg, lo+8), prev_arc + eps);
                    if (std::isfinite(p.dist_sq)) { save(k,p); seg = p.seg_idx; }
                }
                prev = seg;
                prev_arc = res.arc_positions[k];
            }
        }
        if ((mode == 5 || mode == 6) && cache && !cache->read_only && params.compute_full_metrics) {
            if (!cache_lock.owns_lock()) cache_lock = std::unique_lock<std::mutex>(cache->mutex);
            cache->sensor_path = sensor_path;
            cache->matches = res;
        }
        return res;
    }

    if (m <= 2) return res;
    if (mode == 2) {
        // If the individually nearest projections already occur in visit order,
        // their sum attains the lower bound of the ordered matching problem.
        // Bound blocks of consecutive segments to avoid projecting every edge.
        struct Bounds { double xmin, xmax, ymin, ymax; };
        constexpr int block_size = 32;
        std::vector<Bounds> blocks;
        for (int first = 0; first <= last_seg; first += block_size) {
            const auto a = sensor_path[first];
            Bounds box{a.x, a.x, a.y, a.y};
            for (int i = first + 1; i <= std::min(n - 1, first + block_size); ++i) {
                const auto v = sensor_path[i];
                box.xmin = std::min(box.xmin, v.x); box.xmax = std::max(box.xmax, v.x);
                box.ymin = std::min(box.ymin, v.y); box.ymax = std::max(box.ymax, v.y);
            }
            blocks.push_back(box);
        }
        bool in_order = true;
        for (int k = 1; k < m - 1; ++k) {
            SegmentProj best;
            best.dist_sq = std::numeric_limits<double>::infinity();
            for (int first = 0; first <= last_seg; first += block_size) {
                const auto& box = blocks[first / block_size];
                const auto point = cps[k];
                const double dx = point.x - std::clamp(point.x, box.xmin, box.xmax);
                const double dy = point.y - std::clamp(point.y, box.ymin, box.ymax);
                if (dx * dx + dy * dy > best.dist_sq) continue;
                for (int i = first; i <= std::min(last_seg, first + block_size - 1); ++i) {
                    const auto p = project(k, i);
                    if (p.dist_sq < best.dist_sq) best = p;
                }
            }
            if (!std::isfinite(best.dist_sq) || !(best.arc_pos > res.arc_positions[k - 1] + eps) ||
                !(best.arc_pos < length - eps)) {
                in_order = false;
                break;
            }
            save(k, best);
        }
        if (in_order) return res;
    }
    double spacing = length / (m - 1);
    auto window = [&](double center, double radius) {
        return std::make_pair(std::clamp(lower(std::max(0.0,center-radius))-1, 0, last_seg),
                              std::clamp(lower(std::min(length,center+radius)), 0, last_seg));
    };
    auto greedy = [&] {
        for (int k = 1; k < m-1; ++k) {
            const double prev = res.arc_positions[k-1];
            const double center = std::min(length-eps, std::max(k*spacing, prev+2*eps));
            auto [lo, hi] = window(center, spacing);
            auto best = search(k, lo, hi, prev + eps);
            if (!std::isfinite(best.dist_sq)) best = search(k, lo, hi, prev);
            if (!std::isfinite(best.dist_sq)) best = project(k, std::min(last_seg, res.matched_indices[k-1]));
            save(k, best);
        }
    };
    if (mode == 1) { greedy(); return res; }

    struct State {
        SegmentProj projection;
        double cost = std::numeric_limits<double>::infinity();
        int predecessor = -1;
    };
    auto dynamic_match = [&](bool banded) {
        std::vector<std::vector<State>> rows(m-2);
        const double band = params.cp_match_band_mm > 0.0 ? params.cp_match_band_mm
                                                         : std::max(length * 0.05, 2.0 * spacing);
        for (int k = 1; k < m-1; ++k) {
            int lo = 0, hi = last_seg;
            if (banded) {
                const double center = k * spacing;
                auto bounds = window(center, band);
                lo = bounds.first;
                hi = bounds.second;
                if (hi - lo >= 64) {
                    lo = std::max(0, std::clamp(lower(center)-1, 0, last_seg)-32);
                    hi = std::min(last_seg, lo+63);
                }
            }
            auto& row = rows[k-1];
            row.reserve(hi-lo+1);
            size_t cursor = 0;
            int best = -1;
            for (int s = lo; s <= hi; ++s) {
                auto p = project(k,s);
                State entry{p};
                if (k == 1) {
                    if (eps < p.arc_pos && (!banded || p.arc_pos < length-eps))
                        entry.cost = p.dist_sq;
                } else {
                    const auto& prior = rows[k-2];
                    while (cursor < prior.size() && prior[cursor].projection.arc_pos <= p.arc_pos - eps) {
                        if (best < 0 || prior[cursor].cost < prior[best].cost) best = static_cast<int>(cursor);
                        ++cursor;
                    }
                    if (best >= 0) {
                        entry.cost = prior[best].cost + p.dist_sq;
                        entry.predecessor = best;
                    }
                }
                row.push_back(entry);
            }
        }
        const auto& final = rows.back();
        int idx = -1;
        double best_cost = std::numeric_limits<double>::infinity();
        for (size_t j = 0; j < final.size(); ++j) {
            if ((banded ? final[j].projection.arc_pos < length-eps : final[j].projection.arc_pos <= length-eps) &&
                final[j].cost < best_cost) { idx = static_cast<int>(j); best_cost = final[j].cost; }
        }
        if (idx < 0) return false;
        for (int k = m-2; k > 0; --k) {
            const auto& state = rows[k-1][idx];
            save(k,state.projection);
            idx = state.predecessor;
        }
        return true;
    };
    if (!(mode == 3 && dynamic_match(true)) && !dynamic_match(false)) greedy();
    if (cache_hit) enrich();
    return res;
}

} // namespace cam
