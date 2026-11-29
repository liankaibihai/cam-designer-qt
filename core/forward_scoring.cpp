#include "core/forward_scoring.h"

#include "core/curve.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace cam {

std::vector<double> central_diff(const std::vector<double>& values) {
    size_t n = values.size();
    if (n == 0) return {};
    std::vector<double> out(n, 0.0);
    if (n == 1) return out;
    out[0] = values[1] - values[0];
    out[n - 1] = values[n - 1] - values[n - 2];
    for (size_t i = 1; i + 1 < n; ++i) {
        out[i] = 0.5 * (values[i + 1] - values[i - 1]);
    }
    return out;
}

namespace {

double sample_energy(double sum_sq, size_t samples) {
    const double count = static_cast<double>(samples);
    return std::sqrt(sum_sq / count) * count;
}

RouteSteerMetrics route_and_steer_metrics(
    const std::vector<Vec2>& front_route,
    const std::vector<double>& steer_rad,
    bool include_route_curvature) {
    RouteSteerMetrics m;
    size_t n = front_route.size();
    if (include_route_curvature && n >= 3) {
        std::vector<double> xs(n), ys(n);
        for (size_t i = 0; i < n; ++i) {
            xs[i] = front_route[i].x;
            ys[i] = front_route[i].y;
        }
        auto dx = central_diff(xs);
        auto dy = central_diff(ys);
        auto ddx = central_diff(dx);
        auto ddy = central_diff(dy);
        double curv_sq_sum = 0.0;
        double curv_max = std::numeric_limits<double>::quiet_NaN();
        for (size_t i = 0; i < n; ++i) {
            double denom = std::max(1e-12, std::pow(dx[i] * dx[i] + dy[i] * dy[i], 1.5));
            double k = std::abs(dx[i] * ddy[i] - dy[i] * ddx[i]) / denom;
            if (std::isnan(curv_max) || k > curv_max) curv_max = k;
            curv_sq_sum += k * k;
        }
        m.curvature_max = curv_max;
        m.curvature_rms = std::sqrt(curv_sq_sum / static_cast<double>(n));
    }

    size_t klen = steer_rad.size();
    std::vector<double> deg(klen);
    for (size_t i = 0; i < klen; ++i) {
        deg[i] = steer_rad[i] * 180.0 / kPi;
        m.steer_value_sq += deg[i] * deg[i];
        m.steer_max_deg = std::max(m.steer_max_deg, std::abs(deg[i]));
    }
    if (klen > 0) m.steer_rms_deg = std::sqrt(m.steer_value_sq / static_cast<double>(klen));
    if (klen >= 2) {
        for (size_t i = 0; i + 1 < klen; ++i) {
            double v = deg[i + 1] - deg[i];
            m.steer_d1_sq += v * v;
        }
        m.steer_d1_rms = std::sqrt(m.steer_d1_sq / static_cast<double>(klen - 1));
    }
    if (klen >= 3) {
        for (size_t i = 0; i + 2 < klen; ++i) {
            double v = deg[i + 2] - 2.0 * deg[i + 1] + deg[i];
            m.steer_d2_sq += v * v;
        }
        m.steer_d2_rms = std::sqrt(m.steer_d2_sq / static_cast<double>(klen - 2));
    }
    if (klen >= 4) {
        for (size_t i = 0; i + 3 < klen; ++i) {
            double v = deg[i + 3] - 3.0 * deg[i + 2] + 3.0 * deg[i + 1] - deg[i];
            m.steer_d3_sq += v * v;
        }
    }
    return m;
}

ForwardResult evaluate_forward_impl(
    const std::vector<Vec2>& control_points,
    const RouteParams& params,
    bool include_display_data) {
    ForwardResult res;
    res.i_total_used = params.i_total;
    if (control_points.size() < 2) return res;
    auto invalid_geometry = [&](const char* reason) {
        ForwardResult failed;
        failed.i_needed = res.i_needed; // The ratio retry can still recover an undersized first pass.
        failed.i_total_used = res.i_total_used;
        failed.geometry_error = reason;
        return failed;
    };
    if (std::all_of(control_points.begin(), control_points.end(),
                    [&](const Vec2& point) { return point == control_points.front(); }))
        return invalid_geometry("控制点全部重合，无法确定车辆运动方向");

    res.front_route = generate_route_curve(control_points, params.segments_num, params.bezier_index, params.vc_vec);
    if (res.front_route.size() < 2) return res;

    auto kin = compute_vehicle_kinematics(res.front_route, params, include_display_data);
    if (kin.steer_rad.empty())
        return invalid_geometry("路线含零长度或无效方向，无法计算凸轮");
    res.rear_center = std::move(kin.rear_center);
    res.driving_wheel = std::move(kin.driving_wheel);
    res.driven_wheel = std::move(kin.driven_wheel);
    res.sensor_path = std::move(kin.sensor_path);
    res.steer_rad = std::move(kin.steer_rad);

    size_t n_pts = res.driving_wheel.size();
    res.push_mm.resize(n_pts);
    for (size_t i = 0; i < n_pts; ++i) {
        res.push_mm[i] = steer_to_push(res.steer_rad[i], params.car_type, params.c);
    }

    res.cum_driving_arc_mm.assign(n_pts, 0.0);
    double max_step = 0.0, sq_step = 0.0;
    for (size_t i = 1; i < n_pts; ++i) {
        double ds = (res.driving_wheel[i] - res.driving_wheel[i - 1]).norm();
        res.cum_driving_arc_mm[i] = res.cum_driving_arc_mm[i - 1] + ds;
        if (ds > max_step) max_step = ds;
        sq_step += ds * ds;
    }
    res.driving_arc_max_mm = max_step;
    res.driving_arc_rms_mm = (n_pts > 1) ? std::sqrt(sq_step / static_cast<double>(n_pts - 1)) : 0.0;

    // 0x1400e22c2 and 0x1400e22c6 each round a separate division.
    res.i_needed = res.cum_driving_arc_mm.back() / kPi / params.dh;
    double i_eff = params.i_total;
    if (params.auto_bump_i_total && res.i_needed > i_eff) {
        i_eff = std::floor(res.i_needed * 1.03) + 1.0;
    }
    res.i_total_used = i_eff;

    auto [ret_s, ret_p] = close_cam_push_curve(
        res.cum_driving_arc_mm, res.push_mm, params.i_total, params.dh, static_cast<int>(n_pts));
    res.arc_closed_mm = res.cum_driving_arc_mm;
    res.push_closed_mm = res.push_mm;
    if (ret_s.size() > 1) {
        res.arc_closed_mm.insert(res.arc_closed_mm.end(), ret_s.begin() + 1, ret_s.end());
        res.push_closed_mm.insert(res.push_closed_mm.end(), ret_p.begin() + 1, ret_p.end());
    }

    res.theo_cam = compute_theoretical_cam_profile(res.arc_closed_mm, res.push_closed_mm, params.d);
    res.actual_cam = compute_actual_cam_profile(res.theo_cam, params);

    if (res.theo_cam.size() < 3 || res.actual_cam.size() != res.theo_cam.size() ||
        !std::all_of(res.actual_cam.begin(), res.actual_cam.end(), [](const Vec2& p) { return p.is_finite(); }))
        return invalid_geometry("凸轮轮廓缺少有效切线或产生非有限坐标，请检查控制点和小车参数");
    if (!params.compute_full_metrics) return res;
    res.active_weights = params.active_weights;
    res.active_weights.resize(params.active_checkpoints.size(), 10);
    auto cp_match = match_checkpoints(res.sensor_path, params);
    res.matched_route_indices = std::move(cp_match.matched_indices);
    res.cp_dists = std::move(cp_match.dists);
    res.cp_dists_sq = std::move(cp_match.dists_sq);
    res.cp_arc_positions = std::move(cp_match.arc_positions);
    res.cp_proj_points = std::move(cp_match.proj_points);
    res.cp_dist_energy = res.cp_dists.empty() ? 0.0 : norm_energy(res.cp_dists);
    res.max_cp_dist = res.cp_dists.empty() ? 0.0 : *std::max_element(res.cp_dists.begin(), res.cp_dists.end());

    if (res.actual_cam.size() >= 3) {
        auto [cn, fl] = params.full_crossing_check
            ? count_crossings_full(res.actual_cam)
            : count_crossings_fast(res.actual_cam, params.segments_num);
        res.crossing_count = cn;
        res.crossing_flags = std::move(fl);
    }

    auto rs = route_and_steer_metrics(res.front_route, res.steer_rad, include_display_data);
    res.curvature_max = rs.curvature_max;
    res.curvature_rms = rs.curvature_rms;
    res.steer_rms_deg = rs.steer_rms_deg;
    res.steer_max_abs_deg = rs.steer_max_deg;
    res.steer_d1_rms = rs.steer_d1_rms;
    res.steer_d2_rms = rs.steer_d2_rms;

    double t0 = 0.0;
    for (size_t i = 0; i + 1 < control_points.size(); ++i) {
        Vec2 diff = control_points[i + 1] - control_points[i];
        const double length = diff.norm();
        t0 += length * length;
    }

    // The validated closed profile has at least three paired arc/push samples.
    const auto& push = res.push_closed_mm;
    double previous_delta = push[1] - push[0];
    double push_d1_sq = previous_delta * previous_delta;
    double push_d2_sq = 0.0;
    for (size_t i = 2; i < push.size(); ++i) {
        const double delta = push[i] - push[i - 1];
        const double d2 = delta - previous_delta;
        push_d1_sq += delta * delta;
        push_d2_sq += d2 * d2;
        previous_delta = delta;
    }
    const double t5 = sample_energy(push_d1_sq, push.size() - 1);
    const double t6 = sample_energy(push_d2_sq, push.size() - 2);

    double qnan = std::numeric_limits<double>::quiet_NaN();
    double t7 = qnan;
    size_t n_cam = res.theo_cam.size();
    if (n_cam >= 4) {
        double sum_sq = 0.0;
        for (size_t i = 0; i < n_cam - 1; ++i) {
            const auto& next = i + 2 < n_cam ? res.theo_cam[i + 2] : res.theo_cam[1];
            double rc = circumradius(res.theo_cam[i], res.theo_cam[i + 1], next);
            const double kappa = rc > 0.0 ? 1.0 / rc : 0.0;
            sum_sq += kappa * kappa;
        }
        t7 = sample_energy(sum_sq, n_cam - 1);
    }

    double t8 = 0.0;
    size_t n_act = res.actual_cam.size();
    if (n_act >= 2) {
        const double count = static_cast<double>(n_act);
        const double ideal_seg = (params.d + params.d) * kPi / count;
        if (params.arclength_max_mode) {
            double longest = 1e-10;
            for (size_t i = 1; i < n_act; ++i)
                longest = std::max(longest, (res.actual_cam[i] - res.actual_cam[i - 1]).norm());
            t8 = std::abs(ideal_seg / longest) * std::sqrt(count);
        } else {
            double sum_sq = 0.0;
            for (size_t i = 1; i < n_act; ++i) {
                const double length = std::max(1e-10, (res.actual_cam[i] - res.actual_cam[i - 1]).norm());
                const double ratio = ideal_seg / length;
                sum_sq += ratio * ratio;
            }
            t8 = sample_energy(sum_sq, n_act);
        }
    }
    res.arclength_term = t8;
    const double t9 = static_cast<double>(res.crossing_count);

    double t10 = qnan;
    if (n_act >= 2) {
        const auto tangent = [&](size_t i) {
            const size_t prev = i == 0 ? n_act - 1 : i - 1;
            const size_t next = i + 1 == n_act ? 0 : i + 1;
            const Vec2 delta = res.actual_cam[next] - res.actual_cam[prev];
            const double length = delta.norm();
            return Vec2{delta.x / length, delta.y / length};
        };
        auto previous = tangent(0);
        double turn_sq = 0.0;
        for (size_t i = 1; i < n_act; ++i) {
            const auto current = tangent(i);
            const double cosine = previous.dot(current);
            const double turn = std::acos(std::max(-1.0, std::min(1.0, cosine)));
            turn_sq += turn * turn;
            previous = current;
        }
        t10 = sample_energy(turn_sq, n_act - 1);
    }

    double t11 = qnan;
    if (n_act > 0 && res.theo_cam.size() == n_act) {
        double pressure_sq = 0.0;
        double peak_rad = -1.0;
        const double inverse_roller_radius = 1.0 / params.r;
        for (size_t i = 0; i < n_act; ++i) {
            const Vec2& actual = res.actual_cam[i];
            const Vec2 contact = res.theo_cam[i] - actual;
            const double radius = actual.norm();
            const double cosine = (actual.x / radius) * contact.x * inverse_roller_radius +
                                  (actual.y / radius) * contact.y * inverse_roller_radius;
            const double angle = std::acos(std::max(-1.0, std::min(1.0, cosine)));
            pressure_sq += angle * angle;
            if (std::isfinite(cosine)) peak_rad = std::max(peak_rad, angle);
        }
        if (peak_rad >= 0.0) res.max_pressure_angle_deg = peak_rad * 180.0 / kPi;
        t11 = sample_energy(pressure_sq, n_act);
    }

    res.terms = {
        t0, rs.steer_value_sq, rs.steer_d1_sq, rs.steer_d2_sq, rs.steer_d3_sq,
        t5, t6, t7, t8, t9, t10, t11
    };
    return res;
}

ForwardResult retry_if_ratio_exceeded(
    const std::vector<Vec2>& control_points, RouteParams p, double tolerance, bool include_display_data) {
    ForwardResult res = evaluate_forward_impl(control_points, p, include_display_data);
    if (std::isfinite(res.i_needed) && res.i_needed > p.i_total + tolerance) {
        p.i_total = std::floor(res.i_needed * 1.03) + 1.0;
        res = evaluate_forward_impl(control_points, p, include_display_data);
    }
    return res;
}

ForwardResult retry_with_shared_ratio(const std::vector<Vec2>& control_points, RouteParams p,
                                     double shared_ratio, bool include_display_data) {
    if (shared_ratio > 0.0) p.i_total = shared_ratio;
    return retry_if_ratio_exceeded(control_points, std::move(p), 1e-9, include_display_data);
}
} // namespace

RouteSteerMetrics compute_route_and_steer_metrics(
    const std::vector<Vec2>& front_route, const std::vector<double>& steer_rad) {
    return route_and_steer_metrics(front_route, steer_rad, true);
}

ForwardResult evaluate_forward(const std::vector<Vec2>& control_points, const RouteParams& params) {
    return evaluate_forward_impl(control_points, params, true);
}

ForwardResult evaluate_forward_with_retry(
    const std::vector<Vec2>& control_points, const RouteParams& params, double i_total_override) {
    return retry_with_shared_ratio(control_points, params, i_total_override, true);
}

ForwardResult evaluate_candidate_with_retry(
    const std::vector<Vec2>& control_points, const RouteParams& params, double shared_ratio) {
    return retry_with_shared_ratio(control_points, params, shared_ratio, false);
}

ForwardResult evaluate_project_forward(CamProject& project) {
    // The desktop handler (0x140052541) scales its tolerance with the project ratio.
    const double tolerance = std::max(1.0, std::abs(project.i_total)) * 1e-9;
    auto result = retry_if_ratio_exceeded(project.control_points, build_route_params(project), tolerance, true);
    if (!result.front_route.empty()) project.i_total = result.i_total_used;
    return result;
}

GuardSummary compute_guard_summary(const ForwardResult& res) {
    GuardSummary g;
    g.cp_dist_energy = res.cp_dist_energy;
    g.max_cp_dist = res.max_cp_dist;
    g.steer_d1_rms = res.steer_d1_rms;
    g.steer_d2_rms = res.steer_d2_rms;
    size_t n = res.actual_cam.size();
    if (n >= 3) {
        double sum_r = 0.0;
        std::vector<double> radii(n);
        for (size_t i = 0; i < n; ++i) {
            radii[i] = res.actual_cam[i].norm();
            sum_r += radii[i];
        }
        double mean_r = sum_r / static_cast<double>(n);
        double var_r = 0.0;
        for (double rv : radii) {
            double d = rv - mean_r;
            var_r += d * d;
        }
        g.profile_radius_cv = std::sqrt(std::max(0.0, var_r / static_cast<double>(n))) / std::max(1e-12, mean_r);
    }
    return g;
}

double compute_penalty(
    const ForwardResult& res,
    const std::array<double, 12>& denom,
    const std::array<double, 12>& expo,
    double a_cp,
    double b_pow) {
    constexpr double neg_inf = -std::numeric_limits<double>::infinity();
    if (res.cp_dists.empty() ||
        res.cp_dists.size() != res.active_weights.size() ||
        !std::isfinite(a_cp) || a_cp <= 0.0 ||
        !std::isfinite(b_pow) || b_pow <= 0.0) {
        return neg_inf;
    }

    double score = 0.0;
    for (size_t j = 0; j < res.cp_dists.size(); ++j) {
        int w = res.active_weights[j];
        if (w > 0) {
            double d = res.cp_dists[j];
            if (!std::isfinite(d) || d < 0.0) return neg_inf;
            double val = std::pow(std::pow(d / a_cp, b_pow), static_cast<double>(w));
            if (!std::isfinite(val)) return neg_inf;
            score -= val;
        }
    }

    for (size_t i = 0; i < 12; ++i) {
        double t = res.terms[i];
        double dm = denom[i];
        if (!std::isfinite(t) || !std::isfinite(dm) || dm <= 0.0) return neg_inf;
        double val = std::pow(t / dm, expo[i]);
        if (!std::isfinite(val)) return neg_inf;
        score -= val;
    }
    return score;
}

} // namespace cam
