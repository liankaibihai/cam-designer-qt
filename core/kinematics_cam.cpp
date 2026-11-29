#include "core/kinematics_cam.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace cam {

namespace {

constexpr double kEpsLen = 1e-9;

std::vector<double> pascal_row(int order) {
    std::vector<double> coeffs(order + 1, 1.0);
    for (int row = 2; row <= order; ++row) {
        for (int j = row - 1; j >= 1; --j) {
            coeffs[j] += coeffs[j - 1];
        }
    }
    return coeffs;
}

void compute_body_points(
    const Vec2& front_pt,
    const Vec2& axis,
    const RouteParams& params,
    Vec2& rear,
    Vec2& driving,
    Vec2* driven,
    Vec2& sensor) {
    double ax = axis.x, ay = axis.y;
    double rx = ay, ry = -ax;
    rear = {front_pt.x + params.driving_offset.y * ax, front_pt.y + params.driving_offset.y * ay};
    driving = {
        front_pt.x + params.driving_offset.x * rx + params.driving_offset.y * ax,
        front_pt.y + params.driving_offset.x * ry + params.driving_offset.y * ay
    };
    if (driven) {
        *driven = {
            front_pt.x + params.driven_offset.x * rx + params.driven_offset.y * ax,
            front_pt.y + params.driven_offset.x * ry + params.driven_offset.y * ay
        };
    }
    sensor = {
        front_pt.x + params.sensor_offset.x * rx + params.sensor_offset.y * ax,
        front_pt.y + params.sensor_offset.x * ry + params.sensor_offset.y * ay
    };
}

} // namespace

KinematicsOutput compute_vehicle_kinematics(
    const std::vector<Vec2>& front_route,
    const RouteParams& params,
    bool include_rear_and_driven_tracks) {
    KinematicsOutput out;
    int n = static_cast<int>(front_route.size());
    if (n == 0) return out;

    out.driving_wheel.resize(n);
    out.sensor_path.resize(n);
    out.steer_rad.assign(n, 0.0);
    if (include_rear_and_driven_tracks) {
        out.rear_center.resize(n);
        out.driven_wheel.resize(n);
    }

    double vc_len = params.vc_vec.norm();
    if (!(vc_len > 0.0) || !std::isfinite(vc_len)) return {};
    const Vec2 a0{params.vc_vec.x / vc_len, params.vc_vec.y / vc_len};

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const auto tangent_at = [&](int i) {
        if (i == 0) return a0;
        const auto delta = front_route[i + 1] - front_route[i - 1];
        const double length = delta.norm();
        if (!(length > 0.0) || !std::isfinite(length)) return Vec2{qnan, qnan};
        return Vec2{delta.x / length, delta.y / length};
    };

    int order = std::max(0, params.extrap_order);
    auto binom = (order >= 1) ? pascal_row(order) : std::vector<double>{1.0};
    Vec2 end_tangent;
    if (n >= 2) {
        if (order == 0) return {};
        // Extrapolation reads only the last 'order' tangents. Calculate that
        // small suffix directly, then walk the route without a tangent array.
        double sx = 0.0, sy = 0.0, sign = 1.0;
        for (int k = 1; k <= order && k < n; ++k) {
            const Vec2 src = tangent_at(n - 1 - k);
            if (!src.is_finite()) return {};
            sx += sign * binom[k] * src.x;
            sy += sign * binom[k] * src.y;
            sign = -sign;
        }
        double tl = std::hypot(sx, sy);
        if (tl == 0.0) return {};
        end_tangent = {sx / tl, sy / tl};
        if (!end_tangent.is_finite()) return {};
    }

    Vec2 rear;
    for (int i = 0; i < n; ++i) {
        Vec2 axis = a0;
        if (i > 0) {
            const Vec2 delta = front_route[i] - (i == 1 ? front_route[0] : rear);
            const double length = delta.norm();
            if (!(length > 0.0) || !std::isfinite(length)) return {};
            axis = {delta.x / length, delta.y / length};
            const Vec2 tangent = i + 1 < n ? tangent_at(i) : end_tangent;
            if (!tangent.is_finite()) return {};
            const double cosine = std::max(-1.0, std::min(1.0, axis.x * tangent.x + axis.y * tangent.y));
            const double angle = std::acos(cosine);
            out.steer_rad[i] = tangent.y * axis.x - tangent.x * axis.y < 0.0 ? -angle : angle;
        }
        compute_body_points(front_route[i], axis, params, rear, out.driving_wheel[i],
            include_rear_and_driven_tracks ? &out.driven_wheel[i] : nullptr, out.sensor_path[i]);
        if (include_rear_and_driven_tracks) out.rear_center[i] = rear;
    }

    if (order >= 1 && n > 1) {
        double acc = out.steer_rad[0];
        double sign = 1.0;
        for (int k = 1; k <= order && k < n; ++k) {
            acc += sign * binom[k] * out.steer_rad[k];
            sign = -sign;
        }
        out.steer_rad[0] = acc;
    }

    if (n >= 3 && order > 0) {
        int max_idx = std::min(9, n - 2);
        for (int pass = 0; pass < 4; ++pass) {
            for (int idx = 1; idx <= max_idx; ++idx) {
                out.steer_rad[idx] = 0.25 * (out.steer_rad[idx - 1] + 2.0 * out.steer_rad[idx] + out.steer_rad[idx + 1]);
            }
        }
    }

    return out;
}

double steer_to_push(double steer_rad, int car_type, double c) {
    if (car_type == 1 || car_type == 5) return c * std::tan(steer_rad);
    if (car_type == 2) return c * steer_rad;
    if (car_type == 3 || car_type == 4) return c * std::sin(steer_rad);
    return 0.0;
}

double push_to_steer(double push_mm, int car_type, double c, bool clamp_sin) {
    double ratio = push_mm / c;
    if (car_type == 1 || car_type == 5) return std::atan(ratio);
    if (car_type == 2) return ratio;
    if (car_type == 3 || car_type == 4) {
        if (clamp_sin) ratio = std::max(-1.0, std::min(1.0, ratio));
        return std::asin(ratio);
    }
    return 0.0;
}

std::pair<std::vector<double>, std::vector<double>> close_cam_push_curve(
    const std::vector<double>& cum_arc,
    const std::vector<double>& push,
    double i_total,
    double dh,
    int num_route_points) {
    if (cum_arc.size() < 2 || push.size() < 2) return {};

    double s_full = kPi * i_total * dh;
    double s_end = cum_arc.back();
    double ps_end = push.back();
    double ps_start = push.front();

    double ds_end = s_end - cum_arc[cum_arc.size() - 2];
    double dps_end = ps_end - push[push.size() - 2];
    if (dps_end != 0.0) {
        double inv = 1.0 / dps_end;
        ds_end *= inv;
        dps_end *= inv;
    }

    double ds_start = cum_arc[0] - cum_arc[1];
    double dps_start = ps_start - push[1];
    if (dps_start != 0.0) {
        double inv = 1.0 / dps_start;
        ds_start *= inv;
        dps_start *= inv;
    }

    auto [min_it, max_it] = std::minmax_element(push.begin(), push.end());
    double ps_min = *min_it;
    double ps_max = *max_it;

    double target_y1 = 1.2 * (ds_end > 0.0 ? ps_max : ps_min) - ps_end;
    double h1_x = ds_end * target_y1;
    double h1_y = dps_end * target_y1;
    double max_dx = (s_full - s_end) / 3.0;
    if (max_dx < h1_x) {
        double scale = max_dx / h1_x;
        h1_x *= scale;
        h1_y *= scale;
    }

    double target_y2 = 1.2 * (ds_start >= 0.0 ? ps_min : ps_max) - ps_start;
    double h2_x = ds_start * target_y2;
    double h2_y = dps_start * target_y2;
    if (h2_x < -max_dx) {
        double scale = (-max_dx) / h2_x;
        h2_x *= scale;
        h2_y *= scale;
    }

    double cx[4] = {s_end, s_end + h1_x, s_full + h2_x, s_full};
    double cy[4] = {ps_end, ps_end + h1_y, ps_start + h2_y, ps_start};
    constexpr double binom[4] = {1.0, 3.0, 3.0, 1.0};

    int steps = 1;
    if (s_end != 0.0 && std::isfinite(s_end)) {
        const double estimate = (static_cast<double>(num_route_points) / s_end) * (s_full - s_end);
        // CVTTSD2SI and the following signed increment both fall back to one step on overflow.
        if (estimate >= 1.0 && estimate < std::numeric_limits<int32_t>::max()) {
            steps = std::min(200000, static_cast<int>(estimate) + 1);
        }
    }

    std::vector<double> out_s(steps + 1);
    std::vector<double> out_p(steps + 1);
    out_s[0] = cx[0];
    out_p[0] = cy[0];
    for (int k = 1; k <= steps; ++k) {
        double t = static_cast<double>(k) / static_cast<double>(steps);
        double u = 1.0 - t;
        double sx = 0.0, sp = 0.0;
        for (int b_i = 0; b_i < 4; ++b_i) {
            const double w = std::pow(t, b_i) * binom[b_i] * std::pow(u, 3 - b_i);
            sx += w * cx[b_i];
            sp += w * cy[b_i];
        }
        out_s[k] = sx;
        out_p[k] = sp;
    }
    return {std::move(out_s), std::move(out_p)};
}

std::vector<Vec2> compute_theoretical_cam_profile(
    const std::vector<double>& arc_closed,
    const std::vector<double>& push_closed,
    double base_diameter_d) {
    size_t n = arc_closed.size();
    if (n == 0 || push_closed.size() != n) return {};
    double arc_total = arc_closed.back();
    if (std::abs(arc_total) < 1e-12) return {};

    double half_d = 0.5 * base_diameter_d;
    std::vector<Vec2> theo(n);
    for (size_t i = 0; i < n; ++i) {
        const double fraction = arc_closed[i] / arc_total;
        const double theta = (fraction + fraction) * kPi;
        double rad = push_closed[i] + half_d;
        theo[i] = {rad * std::cos(theta), rad * std::sin(theta)};
    }
    if (n >= 2) theo.back() = theo.front();
    return theo;
}

std::vector<Vec2> compute_inclined_follower_profile(
    const std::vector<Vec2>& theo_cam,
    const RouteParams& params) {
    const size_t n = theo_cam.size();
    if (n < 2) return theo_cam;
    std::vector<Vec2> out(n);

    struct PrefixCache {
        bool ready = false;
        std::array<double, 4> dimensions{};
        std::vector<Vec2> theoretical;
        std::vector<Vec2> actual;
    };
    thread_local PrefixCache cache;
    const bool cacheable = n <= 8192;
    const std::array<double, 4> dimensions{params.d, params.c, params.f, params.r};
    size_t reuse_end = 1;
    if (cacheable && cache.ready &&
        std::memcmp(dimensions.data(), cache.dimensions.data(), sizeof(double) * dimensions.size()) == 0) {
        const auto match = std::mismatch(theo_cam.begin(), theo_cam.end(), cache.theoretical.begin(),
            cache.theoretical.end(), [](const Vec2& a, const Vec2& b) {
                return std::memcmp(&a, &b, sizeof(Vec2)) == 0;
            });
        const size_t prefix = static_cast<size_t>(match.first - theo_cam.begin());
        // Contact uses both neighbors. The first point also depends on
        // the end of the closed profile, so always recalculate that point.
        if (prefix > 2) reuse_end = prefix - 1;
    }

    double half_d = 0.5 * params.d;
    double half_f_signed = (params.c >= 0.0) ? (0.5 * params.f) : (-0.5 * params.f);
    double r_roller = params.r;

    for (size_t i = 0; i < n; ++i) {
        if (i > 0 && i < reuse_end) {
            out[i] = cache.actual[i];
            continue;
        }
        const Vec2& p_prev = theo_cam[i == 0 ? n - 2 : i - 1];
        const Vec2& p_cur = theo_cam[i];
        const Vec2& p_next = theo_cam[i + 1 == n ? 1 : i + 1];
        double rad = std::hypot(p_cur.x, p_cur.y);
        if (!(rad >= kEpsLen)) return {};
        double c_eff = (rad > half_d) ? (params.c - half_f_signed) : (params.c + half_f_signed);
        double seg_len = std::hypot(p_next.x - p_prev.x, p_next.y - p_prev.y);
        if (!(seg_len >= kEpsLen)) return {};

        double phi = std::atan((half_d - rad) / c_eff);
        double r_proj = r_roller / std::cos(phi);
        double cos_seg = std::max(-1.0, std::min(1.0,
            ((p_next.x - p_prev.x) * p_cur.x + (p_next.y - p_prev.y) * p_cur.y) / (seg_len * rad)));
        double beta = std::acos(cos_seg) - 0.5 * kPi;
        double tx = std::tan(beta) * r_roller;
        const double length = std::sqrt(r_proj * r_proj + tx * tx);
        if (!(length > 0.0) || !std::isfinite(length)) return {};
        const double ux = (r_roller * tx) / length;
        const double ux_ratio = ux / r_roller;
        const double radicand = 1.0 - ux_ratio * ux_ratio;
        // Use the equivalent positive ratio at the radial limit where subtraction loses all precision.
        const double vy = (radicand > 0.0 ? std::sqrt(radicand) : std::abs(r_proj) / length) * r_proj;
        const double step_dist = std::hypot(ux, vy);
        if (!(step_dist > 0.0) || !std::isfinite(step_dist)) return {};

        double theta_cur = std::acos(std::max(-1.0, std::min(1.0, p_cur.x / rad)));
        if (p_cur.y < 0.0) theta_cur = -theta_cur;
        double theta_n = theta_cur + 0.5 * kPi;
        double ang_off = std::acos(std::max(-1.0, std::min(1.0, (-ux) / step_dist)));
        double total_ang = theta_n + ang_off;
        out[i] = {p_cur.x + step_dist * std::cos(total_ang), p_cur.y + step_dist * std::sin(total_ang)};
    }

    out.back() = out.front();
    if (cacheable) {
        cache.ready = false;
        cache.theoretical = theo_cam;
        cache.actual = out;
        cache.dimensions = dimensions;
        cache.ready = true;
    }
    return out;
}

std::vector<Vec2> compute_actual_cam_profile(
    const std::vector<Vec2>& theo_cam,
    const RouteParams& params) {
    size_t n = theo_cam.size();
    if (params.car_type == 5) {
        return compute_inclined_follower_profile(theo_cam, params);
    }
    if (n < 3) return theo_cam;

    double r_roller = params.r;
    std::vector<Vec2> actual(n);
    for (size_t i = 0; i < n - 1; ++i) {
        const Vec2& p_prev = (i == 0) ? theo_cam[n - 2] : theo_cam[i - 1];
        const Vec2& p_next = theo_cam[i + 1];
        double tx = p_next.x - p_prev.x;
        double ty = p_next.y - p_prev.y;
        const double t_len = std::hypot(tx, ty);
        if (!(t_len > 0.0) || !std::isfinite(t_len)) return {};
        double scale = r_roller / std::max(kEpsLen, t_len);
        actual[i] = {theo_cam[i].x - scale * ty, theo_cam[i].y + scale * tx};
    }
    actual[n - 1] = actual[0];
    return actual;
}

} // namespace cam
