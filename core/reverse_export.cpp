#include "core/reverse_export.h"

#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace cam {

std::pair<std::vector<double>, std::vector<double>> reverse_cam_to_steer(
    const std::vector<Vec2>& cam_points,
    const RouteParams& params,
    const SimOptions& sim_opts) {
    size_t n = cam_points.size();
    if (n < 2) return {};

    std::vector<double> thetas(n, 0.0);
    std::vector<double> steers(n, 0.0);
    double half_d = 0.5 * params.d;

    for (size_t i = 0; i < n; ++i) {
        const Vec2& p = cam_points[i];
        double r = std::hypot(p.x, p.y);
        double th = 0.0;
        if (!sim_opts.strict_acos_unwrap) {
            th = std::atan2(p.y, p.x);
            if (th < 0.0) th += 2.0 * kPi;
            if (i > 0) {
                while (th < thetas[i - 1]) th += 2.0 * kPi;
            }
        } else {
            th = std::acos(p.x / r);
            if (p.y < 0.0) th = (th > 0.0) ? (2.0 * kPi - th) : -th;
            if (sim_opts.force_last_two_pi && i == n - 1) th = 2.0 * kPi;
        }
        thetas[i] = th;
        double ps = r - half_d;
        steers[i] = push_to_steer(ps, params.car_type, params.c, sim_opts.sin_clamp);
    }
    return {std::move(thetas), std::move(steers)};
}

ReverseResult simulate_vehicle_icr(
    const std::vector<double>& thetas,
    const std::vector<double>& steers,
    const RouteParams& params,
    const Vec2& start_front,
    const SimOptions& sim_opts) {
    ReverseResult out;
    out.d = params.d;
    size_t n = thetas.size();
    if (n < 2 || steers.size() != n) return out;

    double i_eff = (sim_opts.i_total_override > 0.0) ? sim_opts.i_total_override : params.i_total;
    std::vector<double> cum_arc(n, 0.0);
    for (size_t i = 0; i < n; ++i) cum_arc[i] = 0.5 * params.dh * i_eff * thetas[i];

    double vc_len = params.vc_vec.norm();
    double psi = (vc_len > 1e-12) ? std::atan2(params.vc_vec.y / vc_len, params.vc_vec.x / vc_len) : 0.0;
    double c0 = std::cos(psi), s0 = std::sin(psi);

    auto place_from_front = [&](const Vec2& fp, double cp, double sp, Vec2& rear, Vec2& drv, Vec2& drn, Vec2& sen) {
        rear = {fp.x + params.driving_offset.y * cp, fp.y + params.driving_offset.y * sp};
        drv  = {fp.x + sp * params.driving_offset.x + cp * params.driving_offset.y,
                fp.y - cp * params.driving_offset.x + sp * params.driving_offset.y};
        drn  = {fp.x + sp * params.driven_offset.x + cp * params.driven_offset.y,
                fp.y - cp * params.driven_offset.x + sp * params.driven_offset.y};
        sen  = {fp.x + sp * params.sensor_offset.x + cp * params.sensor_offset.y,
                fp.y - cp * params.sensor_offset.x + sp * params.sensor_offset.y};
    };

    auto rot_pt = [](const Vec2& p, const Vec2& icr, double c, double s) -> Vec2 {
        double dx = p.x - icr.x, dy = p.y - icr.y;
        return {icr.x + dx * c - dy * s, icr.y + dx * s + dy * c};
    };

    out.front_route.resize(n);
    out.rear_center.resize(n);
    out.driving_wheel.resize(n);
    out.driven_wheel.resize(n);
    out.sensor_path.resize(n);

    out.front_route[0] = start_front;
    place_from_front(out.front_route[0], c0, s0,
        out.rear_center[0], out.driving_wheel[0], out.driven_wheel[0], out.sensor_path[0]);

    double cos_p = c0, sin_p = s0;
    for (size_t i = 0; i + 1 < n; ++i) {
        double ds = cum_arc[i + 1] - cum_arc[i];
        double delta_mid = 0.5 * (steers[i] + steers[i + 1]);
        bool do_translate = std::abs(delta_mid) <= sim_opts.steer_min_rad;
        double denom = 0.0, c_tot = 0.0, s_tot = 0.0;
        if (!do_translate) {
            c_tot = std::cos(psi + delta_mid);
            s_tot = std::sin(psi + delta_mid);
            denom = cos_p * s_tot - sin_p * c_tot;
            if (sim_opts.cross_sin_eps > 0.0) do_translate = (std::abs(denom) <= sim_opts.cross_sin_eps);
            else do_translate = (denom == 0.0);
        }

        if (!do_translate) {
            double tp = ((out.rear_center[i].x - out.front_route[i].x) * (-cos_p) +
                         (-sin_p) * (out.rear_center[i].y - out.front_route[i].y)) / denom;
            Vec2 icr{out.front_route[i].x - s_tot * tp, out.front_route[i].y + c_tot * tp};
            double r_drv = (out.driving_wheel[i] - icr).norm();
            bool too_small = (sim_opts.min_icr_radius > 0.0)
                ? (r_drv <= sim_opts.min_icr_radius)
                : (r_drv == 0.0);
            if (too_small) {
                do_translate = true;
            } else {
                double d_psi = (delta_mid >= 0.0) ? (ds / r_drv) : -(ds / r_drv);
                double cd = std::cos(d_psi), sd = std::sin(d_psi);
                out.front_route[i + 1]   = rot_pt(out.front_route[i], icr, cd, sd);
                out.rear_center[i + 1]   = rot_pt(out.rear_center[i], icr, cd, sd);
                out.driving_wheel[i + 1] = rot_pt(out.driving_wheel[i], icr, cd, sd);
                out.driven_wheel[i + 1]  = rot_pt(out.driven_wheel[i], icr, cd, sd);
                out.sensor_path[i + 1]   = rot_pt(out.sensor_path[i], icr, cd, sd);
                psi += d_psi;
                cos_p = std::cos(psi);
                sin_p = std::sin(psi);
            }
        }

        if (do_translate) {
            double sx = ds * cos_p, sy = ds * sin_p;
            out.front_route[i + 1]   = out.front_route[i] + Vec2{sx, sy};
            out.rear_center[i + 1]   = out.rear_center[i] + Vec2{sx, sy};
            out.driving_wheel[i + 1] = out.driving_wheel[i] + Vec2{sx, sy};
            out.driven_wheel[i + 1]  = out.driven_wheel[i] + Vec2{sx, sy};
            out.sensor_path[i + 1]   = out.sensor_path[i] + Vec2{sx, sy};
        }
    }

    out.steer_rad = steers;
    out.cum_driving_arc_mm = std::move(cum_arc);
    return out;
}

namespace {
bool valid_reverse_track(const ReverseResult& result) {
    const auto finite = [](const Vec2& point) { return point.is_finite(); };
    return result.front_route.size() >= 2 && result.front_route.size() == result.sensor_path.size()
        && std::all_of(result.front_route.begin(), result.front_route.end(), finite)
        && std::all_of(result.sensor_path.begin(), result.sensor_path.end(), finite);
}

int reverse_density(size_t controls, size_t cam_samples, int segments) {
    if (cam_samples >= 80000) return segments;
    const int target = static_cast<int>(std::ceil(100000.0 / static_cast<double>(cam_samples) * segments));
    return std::max(segments, std::min(max_segments_for_controls(controls), target));
}

ReverseResult reverse_from_profile(const ForwardResult& fwd, const RouteParams& params, std::vector<double>* theta = nullptr) {
    SimOptions sim_opts;
    sim_opts.strict_acos_unwrap = true;
    sim_opts.force_last_two_pi = true;
    sim_opts.steer_min_rad = 1e-11;
    sim_opts.sin_clamp = false;
    sim_opts.i_total_override = (fwd.i_total_used > 0.0) ? fwd.i_total_used : params.i_total;

    auto [thetas, steers] = reverse_cam_to_steer(fwd.theo_cam, params, sim_opts);
    ReverseResult rev = simulate_vehicle_icr(thetas, steers, params, fwd.front_route.front(), sim_opts);
    if (theta) *theta = std::move(thetas);
    return rev;
}

} // namespace

std::pair<double, double> compute_reverse_errors(
    const ForwardResult& fwd,
    const ReverseResult& rev) {
    const size_t n = std::min(fwd.front_route.size(), rev.front_route.size());
    double front_max = 0.0;
    double sensor_max = 0.0;
    for (size_t i = 0; i < n; ++i) {
        front_max = std::max(front_max, (fwd.front_route[i] - rev.front_route[i]).norm());
        if (i < fwd.sensor_path.size() && i < rev.sensor_path.size()) {
            sensor_max = std::max(sensor_max, (fwd.sensor_path[i] - rev.sensor_path[i]).norm());
        }
    }
    return {front_max, sensor_max};
}

namespace {
std::optional<RouteTracking> tracking_on_profile(const ForwardResult& forward, const RouteParams& params) {
    if (forward.theo_cam.size() < 2 || forward.front_route.empty()) return {};
    auto reverse = reverse_from_profile(forward, params);
    if (!valid_reverse_track(reverse) || reverse.sensor_path.size() < forward.sensor_path.size()) return {};
    RouteTracking result;
    result.closure_mm = compute_reverse_errors(forward, reverse);
    result.cam_crossings = forward.crossing_count;
    result.pressure_deg = forward.max_pressure_angle_deg;
    // The remainder is the cam return stroke, after the finish checkpoint.
    reverse.sensor_path.resize(forward.sensor_path.size());
    auto match = match_checkpoints(reverse.sensor_path, params);
    if (match.dists.size() != params.active_checkpoints.size() || match.arc_positions.size() < 2) return {};
    for (size_t k = 0; k < match.dists.size(); ++k) {
        if (!std::isfinite(match.dists[k]) || !std::isfinite(match.arc_positions[k]) ||
            (k && match.arc_positions[k] <= match.arc_positions[k - 1])) return {};
        result.offsets.push_back(match.proj_points[k] - params.active_checkpoints[k]);
    }
    result.visits = std::move(match.dists);
    return result;
}
} // namespace

std::optional<RouteTracking> dense_route_tracking(
    const std::vector<Vec2>& controls, RouteParams params, const ForwardResult& preview, bool score_cam) {
    if (preview.theo_cam.size() < 2 || preview.front_route.empty()) return {};
    const int density = reverse_density(controls.size(), preview.theo_cam.size(), params.segments_num);
    ForwardResult dense;
    const ForwardResult* forward = &preview;
    params.i_total = preview.i_total_used;
    if (density > params.segments_num) {
        params.segments_num = density;
        params.extrap_order = extrapolation_order(density, params.bezier_index);
        params.compute_full_metrics = score_cam;
        dense = evaluate_forward_with_retry(controls, params, params.i_total);
        if (dense.theo_cam.size() < 2 || dense.front_route.empty() || dense.i_total_used != params.i_total) return {};
        forward = &dense;
    }
    return tracking_on_profile(*forward, params);
}

ReverseAutoDenseResult run_reverse_simulation_auto_dense(
    const CamProject& project,
    const std::vector<double>* cached_theta,
    const std::vector<double>* cached_steer,
    const ForwardResult* initial_forward) {
    ReverseAutoDenseResult out;
    CamProject work = project;

    if (cached_theta && cached_steer &&
        cached_theta->size() == cached_steer->size() &&
        cached_theta->size() >= 2) {
        RouteParams params = build_route_params(work);
        SimOptions opts;
        opts.strict_acos_unwrap = true;
        opts.force_last_two_pi = true;
        opts.steer_min_rad = 1e-11;
        opts.sin_clamp = false;
        Vec2 start_fp = (initial_forward && !initial_forward->front_route.empty())
            ? initial_forward->front_route.front()
            : Vec2{0.0, 0.0};
        ReverseResult res = simulate_vehicle_icr(*cached_theta, *cached_steer, params, start_fp, opts);
        if (!valid_reverse_track(res)) {
            out.error_message = "reverse simulation failed on cached steer";
            return out;
        }
        out.ok = true;
        out.project_used = work;
        if (initial_forward) {
            out.forward_used = *initial_forward;
            res.cam_profile = initial_forward->theo_cam;
        }
        out.reverse_result = std::move(res);
        out.cam_theta_rad = *cached_theta;
        out.used_segments_num = work.segments_num;
        out.used_cached_steer = true;
        return out;
    }

    if (work.control_points.size() < 2) {
        out.error_message = "insufficient control points";
        return out;
    }

    ForwardResult fwd;
    if (initial_forward && !initial_forward->theo_cam.empty()) {
        fwd = *initial_forward;
    } else {
        RouteParams p0 = build_route_params(work);
        fwd = evaluate_forward_with_retry(work.control_points, p0);
        if (fwd.i_total_used > work.i_total) work.i_total = fwd.i_total_used;
    }

    size_t n_cam = fwd.theo_cam.size();
    if (n_cam < 2) {
        out.error_message = "forward theoretical cam curve empty";
        return out;
    }

    int cur_segs = std::max(3, work.segments_num);
    const int target_segs = reverse_density(work.control_points.size(), n_cam, cur_segs);
    if (target_segs > cur_segs) {
        work.segments_num = target_segs;
        RouteParams p_dense = build_route_params(work);
        ForwardResult fwd_dense = evaluate_forward_with_retry(work.control_points, p_dense);
        if (!fwd_dense.theo_cam.empty()) {
            fwd = std::move(fwd_dense);
            if (fwd.i_total_used > work.i_total) work.i_total = fwd.i_total_used;
            out.was_auto_densified = true;
        }
    }

    if (fwd.theo_cam.size() < 2 || fwd.front_route.empty()) {
        out.error_message = "densified forward curve invalid";
        return out;
    }

    RouteParams p_final = build_route_params(work);
    std::vector<double> thetas;
    auto rev = reverse_from_profile(fwd, p_final, &thetas);
    rev.cam_profile = fwd.theo_cam;

    if (!valid_reverse_track(rev)) {
        out.error_message = "reverse simulation produced non-finite points";
        return out;
    }

    out.ok = true;
    out.used_segments_num = work.segments_num;
    out.project_used = std::move(work);
    out.forward_used = std::move(fwd);
    out.reverse_result = std::move(rev);
    out.cam_theta_rad = std::move(thetas);
    return out;
}

ReverseAutoDenseResult replay_locked_reverse(
    const CamProject& project, const ReverseAutoDenseResult& locked) {
    if (!locked.ok || !locked.forward_used || locked.forward_used->actual_cam.empty() ||
        locked.cam_theta_rad.size() < 2 ||
        locked.cam_theta_rad.size() != locked.reverse_result.steer_rad.size()) {
        ReverseAutoDenseResult result;
        result.error_message = "反推失败：凸轮锁定集无效";
        return result;
    }

    auto result = run_reverse_simulation_auto_dense(
        project, &locked.cam_theta_rad, &locked.reverse_result.steer_rad, &*locked.forward_used);
    if (result.ok) {
        result.used_segments_num = locked.used_segments_num;
        result.was_auto_densified = locked.was_auto_densified;
    }
    return result;
}

const char* export_curve_name(int export_type) {
    switch (export_type) {
        case 1: return "打卡点集";
        case 2: return "控制点集";
        case 3: return "前轮点集";
        case 4: return "车身点集";
        case 5: return "主动轮点集";
        case 6: return "从动轮点集";
        case 7: return "传感器点集";
        case 8: return "前轮转角数据";
        case 9: return "理论凸轮轮廓点集";
        case 10: return "实际凸轮轮廓点集";
        default: return "Curve";
    }
}

const char* export_file_extension(const std::string& format) {
    if (format.starts_with("scr_")) return "scr";
    if (format == "ibl") return "ibl";
    if (format == "dat") return "dat";
    if (format == "xls") return "xls";
    return "txt";
}

std::pair<ForwardResult, int> prepare_export_contour(
    const std::vector<Vec2>& control_points,
    const RouteParams& params,
    int export_type) {
    RouteParams p = params;
    ForwardResult res = evaluate_forward_with_retry(control_points, p);
    auto recalculate = [&](int segments) {
        p.segments_num = segments;
        p.extrap_order = extrapolation_order(segments, p.bezier_index);
        res = evaluate_forward_with_retry(control_points, p);
    };
    const size_t count = res.actual_cam.size();
    if (count >= 3 && count <= 999) {
        const int target = std::clamp(static_cast<int>(std::ceil(p.segments_num * 10000.0 / count)), 3, 10000);
        if (target != p.segments_num) recalculate(target);
    }
    auto crosses = [&] {
        return std::any_of(res.crossing_flags.begin(), res.crossing_flags.end(), [](int flag) { return flag != 0; });
    };
    int attempts = 0;
    while (export_type == 10 && crosses() && p.segments_num >= 6 && attempts < 20) {
        recalculate((p.segments_num + 1) / 2);
        ++attempts;
        if (crosses() || res.actual_cam.empty()) continue;
        const int decrement = std::max(1, p.segments_num / 10);
        recalculate(std::min(10000, p.segments_num * 2));
        ++attempts;
        while (crosses() && attempts < 20 && p.segments_num - decrement >= 3) {
            recalculate(p.segments_num - decrement);
            ++attempts;
        }
        break;
    }
    return {std::move(res), p.segments_num};
}

namespace {
std::vector<Vec2> pair_export_samples(const std::vector<double>& x, const std::vector<double>& y,
                                      double y_scale = 1.0) {
    const size_t n = std::min(x.size(), y.size());
    std::vector<Vec2> pts;
    pts.reserve(n);
    for (size_t i = 0; i < n; ++i) pts.emplace_back(x[i], y[i] * y_scale);
    return pts;
}
} // namespace

std::vector<Vec2> extract_export_points(
    const ForwardResult& res, const std::vector<Vec2>& control_points, int export_type) {
    switch (export_type) {
        case 1: return control_points;
        case 2: return res.front_route;
        case 3: return res.rear_center;
        case 4: return res.driving_wheel;
        case 5: return res.driven_wheel;
        case 6: return res.sensor_path;
        case 7: return pair_export_samples(res.cum_driving_arc_mm, res.steer_rad, 180.0 / kPi);
        case 8: return pair_export_samples(res.arc_closed_mm, res.push_closed_mm);
        case 9: return res.theo_cam;
        case 10: return res.actual_cam;
        default: return {};
    }
}

std::vector<Vec2> extract_export_points(
    const ForwardResult& res, const CamProject& project, int export_type) {
    if (export_type == 1) {
        std::vector<Vec2> pts;
        for (const Checkpoint& cp : project.checkpoints) {
            if (cp.is_active()) pts.emplace_back(cp.x, cp.y);
        }
        return pts;
    }
    if (export_type == 8) return pair_export_samples(res.cum_driving_arc_mm, res.steer_rad);
    // The desktop numbering inserts checkpoints before controls and omits the push curve.
    const int legacy_type = export_type >= 2 && export_type <= 7 ? export_type - 1 : export_type;
    return extract_export_points(res, project.control_points, legacy_type);
}

std::string format_export_text(
    const std::vector<Vec2>& points,
    int export_type,
    const std::string& fmt) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(fmt == "txt_sw" ? 2 : 12);

    if (fmt == "txt_sw") {
        bool has_prev = false;
        Vec2 prev{};
        for (const auto& pt : points) {
            double qx = std::round(100.0 * pt.x) / 100.0;
            double qy = std::round(100.0 * pt.y) / 100.0;
            if (!has_prev || qx != prev.x || qy != prev.y) {
                oss << qx << '\t' << qy << "\t0\n";
                prev = {qx, qy};
                has_prev = true;
            }
        }
    } else if (fmt == "txt_high" || fmt == "dat") {
        for (const auto& pt : points) {
            oss << pt.x << '\t' << pt.y << "\t0\n";
        }
    } else if (fmt == "ibl") {
        oss << "open\narclength\nbegin section\nbegin curve\n";
        for (size_t i = 0; i < points.size(); ++i) {
            oss << i + 1 << '\t' << points[i].x << '\t' << points[i].y << "\t0\n";
        }
    } else if (fmt == "xls") {
        oss << "<?xml version=\"1.0\"?>\n";
        oss << "<Workbook xmlns=\"urn:schemas-microsoft-com:office:spreadsheet\" "
               "xmlns:ss=\"urn:schemas-microsoft-com:office:spreadsheet\">\n";
        oss << "<Worksheet ss:Name=\"" << export_curve_name(export_type) << "\"><Table>\n";
        for (const auto& pt : points) {
            oss << "<Row><Cell><Data ss:Type=\"Number\">" << pt.x
                << "</Data></Cell><Cell><Data ss:Type=\"Number\">" << pt.y << "</Data></Cell></Row>\n";
        }
        oss << "</Table></Worksheet></Workbook>\n";
    } else if (fmt == "scr_line" || fmt == "scr_spline") {
        oss << (fmt == "scr_line" ? "line\n" : "spline\n");
        for (const auto& pt : points) {
            oss << pt.x << ',' << pt.y << '\n';
        }
        oss << (fmt == "scr_line" ? "\n" : "\n\n\n");
        if (export_type == 9 || export_type == 10) {
            oss << "circle\n0.000000,0.000000\n5.000000\n";
        }
    } else if (fmt == "scr_arc") {
        for (size_t i = 0; i + 2 < points.size(); i += 2) {
            oss << "arc\n";
            for (size_t j = i; j <= i + 2; ++j) oss << points[j].x << ',' << points[j].y << '\n';
        }
        if (export_type == 9 || export_type == 10) {
            oss << "circle\n0.000000,0.000000\n5.000000\n";
        }
    }
    return oss.str();
}

} // namespace cam
