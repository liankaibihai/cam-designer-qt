#include "core/curve.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace cam {

namespace {

constexpr double kEpsNorm = 1e-9;
constexpr double kAlignmentLength = 1e-12;
constexpr double kMaxAlignDeg = 30.0;
constexpr double kMinAlignDeg = 1e-7;
constexpr size_t kCachedWindowSlots = 65536;

std::vector<double> pascal_row(int degree) {
    std::vector<double> coeffs(degree + 1, 1.0);
    for (int row = 2; row <= degree; ++row) {
        for (int j = row - 1; j >= 1; --j) {
            coeffs[j] += coeffs[j - 1];
        }
    }
    return coeffs;
}

struct WindowWeights {
    std::vector<double> hann;
    std::vector<double> bernstein;
};

double hann_weight(int sample, int steps) {
    return 0.5 * std::cos((2.0 * kPi * sample) / steps - kPi) + 0.5;
}

double bernstein_weight(double t, double omt, int degree, int k, double binomial) {
    return std::pow(t, k) * binomial * std::pow(omt, degree - k);
}

// Candidate coordinates change, but the window weights depend only on degree and sampling.
// Each cached sampling configuration uses at most 1 MiB of coefficient data.
class WindowWeightCache {
public:
    bool matches(int segments, int max_degree) const {
        return segments == segments_ && max_degree == max_degree_;
    }
    void configure(int segments, int max_degree) {
        if (matches(segments, max_degree)) return;
        segments_ = segments;
        max_degree_ = max_degree;
        remaining_ = capacity;
        windows_.clear();
        const int degree_limit = static_cast<int>(std::sqrt(static_cast<double>(capacity / segments)));
        windows_.resize(std::min(max_degree, degree_limit) + 1);
        get(max_degree); // Reserve the full-width window before the shorter end windows.
    }

    const WindowWeights* get(int degree) {
        if (static_cast<size_t>(degree) >= windows_.size()) return nullptr;
        auto& window = windows_[degree];
        if (!window.bernstein.empty()) return &window;
        const int steps = degree * segments_;
        const size_t basis_count = static_cast<size_t>(steps) * (degree + 1);
        if (basis_count > remaining_) return nullptr;
        WindowWeights weights;
        weights.bernstein.reserve(basis_count);
        if (static_cast<size_t>(steps) + 1 <= remaining_ - basis_count) {
            weights.hann.resize(steps + 1);
            for (int j = 0; j <= steps; ++j) weights.hann[j] = hann_weight(j, steps);
        }
        const auto binom = pascal_row(degree);
        for (int j = 1; j <= steps; ++j) {
            const double t = static_cast<double>(j) / steps;
            for (int k = 0; k <= degree; ++k) {
                weights.bernstein.push_back(bernstein_weight(t, 1.0 - t, degree, k, binom[k]));
            }
        }
        remaining_ -= basis_count + weights.hann.size();
        window = std::move(weights);
        return &window;
    }

private:
    static constexpr size_t capacity = 131072;
    int segments_ = 0;
    int max_degree_ = 0;
    size_t remaining_ = 0;
    std::vector<WindowWeights> windows_;
};

struct SampledWindows {
    int segments = 0;
    int order = 0;
    bool ready = false;
    std::vector<Vec2> controls;
    std::vector<Vec2> positions;
    std::vector<double> weights;
    std::vector<bool> has_weight;
};

Vec2 rotate_around(const Vec2& p, const Vec2& origin, double angle_rad) {
    double dx = p.x - origin.x;
    double dy = p.y - origin.y;
    double c = std::cos(angle_rad);
    double s = std::sin(angle_rad);
    return {(dx * c - dy * s) + origin.x, (dx * s + dy * c) + origin.y};
}

} // namespace

int extrapolation_order(int segments_num, int bezier_index, double power) {
    int s = std::max(1, segments_num);
    int k = std::max(1, bezier_index);
    return static_cast<int>(std::ceil(std::pow(static_cast<double>(s) / static_cast<double>(k), power)));
}

std::vector<Vec2> generate_route_curve(
    const std::vector<Vec2>& control_points,
    int segments_num,
    int bezier_index,
    const Vec2& vc_unit) {
    int n = static_cast<int>(control_points.size());
    if (n == 0) return {};
    std::vector<Vec2> work = control_points;
    if (n == 1) return work;

    double vc_len = std::sqrt(vc_unit.norm2());
    if (vc_len > kEpsNorm) {
        double vx = vc_unit.x / vc_len;
        double vy = vc_unit.y / vc_len;
        const auto first_segment = work[1] - work[0];
        double seg1_len = std::sqrt(first_segment.norm2());
        if (seg1_len > kEpsNorm) {
            work[1] = {work[0].x + seg1_len * vx, work[0].y + seg1_len * vy};
        }
    }

    int K = std::max(2, bezier_index);
    int S = std::max(1, segments_num);
    int total_steps = (n - 1) * S;
    int w_end = n + K - 2;
    if (w_end < 3 || total_steps < 0) return {};

    const size_t num_out = static_cast<size_t>(total_steps) + 1;
    const size_t slots = num_out * static_cast<size_t>(K);
    // Route optimization alternates between its search and verification grids.
    // Keep both small grids local to this worker; larger grids use temporary storage.
    struct Grid { WindowWeightCache weights; SampledWindows samples; };
    thread_local std::array<Grid, 2> grids;
    thread_local size_t recent = 0;
    const int degree = std::min(n - 1, K);
    if (!grids[recent].weights.matches(S, degree)) recent = 1 - recent;
    auto& weight_cache = grids[recent].weights;
    weight_cache.configure(S, degree);
    SampledWindows temporary;
    auto& windows = slots <= kCachedWindowSlots ? grids[recent].samples : temporary;
    const bool reuse = windows.ready && windows.segments == S && windows.order == K &&
                       windows.controls.size() == work.size();
    windows.ready = false;
    if (!reuse) {
        windows.positions.assign(slots, {});
        windows.weights.assign(slots, 0.0);
        windows.has_weight.resize(num_out);
    }

    for (int w = 3; w <= w_end; ++w) {
        int i_start_1b = std::max(1, w - K);
        int i_end_1b = std::min(n, w);
        int u1 = i_start_1b - 1;
        int u2 = i_end_1b - 1;
        int deg = u2 - u1;
        int sub_steps = deg * S;
        int slot = (w - 3) % K;
        if (sub_steps <= 0) continue;
        if (reuse && std::memcmp(work.data() + u1, windows.controls.data() + u1,
                                 static_cast<size_t>(deg + 1) * sizeof(Vec2)) == 0) continue;

        const auto* weights = weight_cache.get(deg);
        const auto binom = weights ? std::vector<double>{} : pascal_row(deg);
        size_t base_g = static_cast<size_t>(u1) * static_cast<size_t>(S);
        windows.positions[base_g * K + slot] = work[u1];

        // The next window in this slot overwrites their shared endpoint.
        const int last_sample = w <= w_end - K ? sub_steps - 1 : sub_steps;
        if (!reuse) {
            for (int j = 0; j <= last_sample; ++j) {
                const size_t g = base_g + static_cast<size_t>(j);
                windows.weights[g * K + slot] = weights && !weights->hann.empty() ? weights->hann[j]
                    : hann_weight(j, sub_steps);
            }
        }

        for (int j = 1; j <= last_sample; ++j) {
            double t = static_cast<double>(j) / static_cast<double>(sub_steps);
            double omt = 1.0 - t;
            double px = 0.0;
            double py = 0.0;
            for (int k_idx = 0; k_idx <= deg; ++k_idx) {
                const size_t index = static_cast<size_t>(j - 1) * (deg + 1) + k_idx;
                const double b = weights ? weights->bernstein[index]
                    : bernstein_weight(t, omt, deg, k_idx, binom[k_idx]);
                px += b * work[u1 + k_idx].x;
                py += b * work[u1 + k_idx].y;
            }
            size_t g = base_g + static_cast<size_t>(j);
            windows.positions[g * K + slot] = {px, py};
        }
    }

    if (!reuse) {
        windows.weights[0] = 1.0;
        windows.weights[static_cast<size_t>(total_steps) * K + (w_end - 3) % K] = 1.0;
        for (size_t g = 0; g < num_out; ++g) {
            const size_t offset = g * K;
            double sum = 0.0;
            for (int s_idx = 0; s_idx < K; ++s_idx) sum += windows.weights[offset + s_idx];
            windows.has_weight[g] = sum != 0.0;
            if (windows.has_weight[g]) {
                for (int s_idx = 0; s_idx < K; ++s_idx) windows.weights[offset + s_idx] /= sum;
            }
        }
    }
    windows.segments = S;
    windows.order = K;
    windows.controls = std::move(work);
    windows.ready = true;

    std::vector<Vec2> out(num_out);
    for (size_t g = 0; g < num_out; ++g) {
        if (!windows.has_weight[g]) continue;
        const size_t offset = g * K;
        double sx = 0.0;
        double sy = 0.0;
        for (int s_idx = 0; s_idx < K; ++s_idx) {
            const size_t i = offset + s_idx;
            sx += windows.weights[i] * windows.positions[i].x;
            sy += windows.weights[i] * windows.positions[i].y;
        }
        out[g] = {sx, sy};
    }

    if (out.size() > 3 && vc_len >= kAlignmentLength) {
        double dx = out[1].x - out[0].x;
        double dy = out[1].y - out[0].y;
        double d0 = std::sqrt(dx * dx + dy * dy);
        if (d0 >= kAlignmentLength) {
            double ux = dx / d0;
            double uy = dy / d0;
            double vx = vc_unit.x / vc_len;
            double vy = vc_unit.y / vc_len;
            double ang_rad = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
            double ang_deg = ang_rad * 180.0 / kPi;
            if (ang_deg >= kMaxAlignDeg) ang_deg = kMaxAlignDeg;
            else if (ang_deg <= -kMaxAlignDeg) ang_deg = -kMaxAlignDeg;

            if (std::abs(ang_deg) >= kMinAlignDeg) {
                int m = std::min(static_cast<int>(out.size()) - 1, std::max(3, S)) - 2;
                if (m > 0) {
                    double denom = static_cast<double>(m);
                    for (int idx = m; idx >= 0; --idx) {
                        double rot_rad = (static_cast<double>(idx) / denom) * ang_deg * kPi / 180.0;
                        int step_idx = m + 1 - idx;
                        out[step_idx] = rotate_around(out[step_idx], out[0], rot_rad);
                    }
                }
            }
        }
    }
    return out;
}

std::vector<Vec2> resample_control_points(
    const std::vector<Vec2>& control_points,
    int target_count,
    const Vec2& vc_unit) {
    int n = static_cast<int>(control_points.size());
    if (n == 0 || target_count < 2) return {};
    if (n == 1) return std::vector<Vec2>(target_count, control_points[0]);

    std::vector<Vec2> src;
    if (n < target_count) {
        constexpr double handle_epsilon = 1e-10;
        const int samples_per_seg = static_cast<int>(std::ceil(std::sqrt((3.0 * n - 2) * target_count)));
        const double direction_length = vc_unit.norm();
        Vec2 tangent = direction_length > 0.0 ? vc_unit * (1.0 / direction_length) : Vec2{};
        src.push_back(control_points.front());
        for (int i = 0; i < n - 1; ++i) {
            const Vec2 p0 = control_points[i];
            const Vec2 p3 = control_points[i + 1];
            const Vec2 chord = p3 - p0;
            const double length = chord.norm();
            const double handle = std::max(handle_epsilon, 0.5 * length);
            const Vec2 p1 = p0 + tangent * handle;
            Vec2 p2;
            if (i + 2 < n) {
                const Vec2 central = control_points[i + 2] - p0;
                tangent = central * (1.0 / std::max(handle_epsilon, central.norm()));
                p2 = p3 - tangent * handle;
            } else {
                // The last incoming handle is the reflection of the first handle's
                // axial displacement about the chord midpoint (FUN_1400d3480).
                const double advance = length - (p1 - p0).dot(chord) / handle;
                p2 = p1 + chord * (advance / std::max(handle_epsilon, length));
            }
            for (int s = 1; s <= samples_per_seg; ++s) {
                double t = static_cast<double>(s) / static_cast<double>(samples_per_seg);
                double u = 1.0 - t;
                double b0 = u * u * u;
                double b1 = 3.0 * u * u * t;
                double b2 = 3.0 * u * t * t;
                double b3 = t * t * t;
                src.push_back({
                    b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
                    b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y
                });
            }
        }
    } else {
        src = control_points;
    }

    std::vector<double> lengths(src.size()-1);
    double total = 0.0;
    for (size_t i = 0; i < lengths.size(); ++i) {
        lengths[i] = (src[i+1] - src[i]).norm();
        total += lengths[i];
    }
    const double step = total / (target_count-1);
    std::vector<Vec2> res(target_count);
    res.front() = src.front();
    res.back() = src.back();
    double target_arc = step;
    double start_arc = 0.0;
    int k = 1;
    for (size_t i = 0; i < lengths.size(); ++i) {
        const double size = lengths[i];
        const Vec2 direction = (src[i+1] - src[i]) * (1.0 / std::max(1e-10, size));
        Vec2 point = src[i];
        while (k < target_count-1 && target_arc <= start_arc+size) {
            point = point + direction * std::min(step, target_arc-start_arc);
            res[k++] = point;
            target_arc += step;
        }
        start_arc += size;
    }
    return res;
}

} // namespace cam
