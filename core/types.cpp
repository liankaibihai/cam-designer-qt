#include "core/types.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>

namespace cam {

namespace {

double clamp_double(double val, double lo, double hi, double def) {
    if (!std::isfinite(val)) return def;
    return std::min(hi, std::max(lo, val));
}

int clamp_int(int val, int lo, int hi) {
    return std::min(hi, std::max(lo, val));
}

double positive_mod_360(double deg) {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    if (r == 0.0) r = 0.0;
    return r;
}

} // namespace

int max_segments_for_controls(size_t num_control_points) {
    int denom = std::max(1, static_cast<int>(num_control_points) - 1);
    int limit = 1199999 / denom;
    return std::min(10000, std::max(3, limit));
}

std::vector<std::string> validate_project(CamProject& proj) {
    std::vector<std::string> warnings;
    // FUN_1400c22d0 / FUN_1400c2480 restore the field's fallback on import.
    auto restore = [&](auto& value, auto lo, auto hi, auto fallback, const char* field) {
        if (!(lo <= value && value <= hi)) {
            value = fallback;
            warnings.emplace_back(std::string(field) + " outside allowed range -> default");
        }
    };
    restore(proj.car_type, 1, 5, 1, "car_type");
    restore(proj.dh, 1e-6, 1e6, 150.0, "dh");
    restore(proj.i_total, 1e-6, 1e6, 37.4, "i_total");
    restore(proj.r, 1e-6, 1e5, 1.0, "r");
    restore(proj.d, 1e-6, 1e6, 150.0, "d");
    restore(proj.f, 1e-6, 1e5, 5.0, "f");
    if (!std::isfinite(proj.c) || std::abs(proj.c) < 1e-12) {
        proj.c = 20.0;
        warnings.emplace_back("c clamped to 20.0");
    }

    restore(proj.xmin, -1e7, 1e7, 0.0, "xmin");
    restore(proj.xmax, -1e7, 1e7, 6000.0, "xmax");
    if (proj.xmin >= proj.xmax) {
        proj.xmin = 0.0;
        proj.xmax = 6000.0;
        warnings.emplace_back("xmin/xmax reset to defaults");
    }
    restore(proj.ymin, -1e7, 1e7, 0.0, "ymin");
    restore(proj.ymax, -1e7, 1e7, 6000.0, "ymax");
    if (proj.ymin >= proj.ymax) {
        proj.ymin = 0.0;
        proj.ymax = 6000.0;
        warnings.emplace_back("ymin/ymax reset to defaults");
    }

    restore(proj.driving_x, -1e6, 1e6, -18.85, "driving_x");
    restore(proj.driving_y, -1e6, 1e6, -120.0, "driving_y");
    restore(proj.driven_x, -1e6, 1e6, 140.0, "driven_x");
    restore(proj.driven_y, -1e6, 1e6, -120.0, "driven_y");
    restore(proj.sensor_x, -1e6, 1e6, 80.0, "sensor_x");
    restore(proj.sensor_y, -1e6, 1e6, 0.0, "sensor_y");

    if (!std::isfinite(proj.vc_angle)) {
        proj.vc_angle = 0.0;
        warnings.emplace_back("vc_angle non-finite -> 0");
    } else {
        proj.vc_angle = positive_mod_360(proj.vc_angle);
    }

    restore(proj.train_times, 1, 100000, 300, "train_times");
    restore(proj.control_points_num, 10, 1000, 50, "control_points_num");
    if (proj.segments_num < 3) {
        proj.segments_num = 100;
        warnings.emplace_back("segments_num below minimum -> default");
    }
    const int max_segs = max_segments_for_controls(proj.control_points.size());
    if (proj.segments_num > max_segs) {
        proj.segments_num = max_segs;
        warnings.emplace_back("segments_num clamped to dynamic upper bound");
    }
    restore(proj.bezier_index, 2, 1000, 10, "bezier_index");
    const auto nonfinite = [](const auto& p) { return !std::isfinite(p.x) || !std::isfinite(p.y); };
    if (std::erase_if(proj.checkpoints, nonfinite))
        warnings.emplace_back("checkpoints: non-finite coordinates dropped");
    if (std::erase_if(proj.control_points, nonfinite))
        warnings.emplace_back("control_points: non-finite coordinates dropped");
    const auto count = proj.control_points.size();
    if (count >= 2 && static_cast<size_t>(proj.bezier_index) >= count) {
        proj.bezier_index = std::clamp(static_cast<int>(count) - 1, 2, 10);
        warnings.emplace_back("bezier >= control points -> clamped");
    }
    if (!proj.gradient.empty() && proj.gradient.size() != count) {
        proj.gradient.assign(count, Vec2{});
        warnings.emplace_back("optimal_gradient: size mismatch -> zeros");
    }
    restore(proj.gradient_force, 1e-6, 1e6, 0.3, "gradient_force");
    restore(proj.study_rate, 1e-6, 1.0, 0.3, "study_rate");
    restore(proj.smooth_rate, 1e-6, 1.0, 0.3, "smooth_rate");
    restore(proj.disturb_gap, 1.0, 1e5, 100.0, "disturb_gap");
    restore(proj.disturb_index, 0.0, 1000.0, 1.0, "disturb_index");
    restore(proj.export_type, 1, 10, 10, "export_type");

    double wsum = 0.0;
    for (size_t i = 0; i < proj.index_weights.size(); ++i) {
        double& w = proj.index_weights[i];
        if (!std::isfinite(w) || w < 0.0 || w > 1e6) {
            w = DEFAULT_B2_WEIGHTS[i];
            warnings.emplace_back("index" + std::to_string(i + 1) + " out of range -> default");
        }
        wsum += w;
    }
    if (wsum <= 1e-12) {
        proj.index_weights = DEFAULT_B2_WEIGHTS;
        warnings.emplace_back("weights sum <= 1e-12 -> defaults");
    }
    return warnings;
}

std::pair<double, bool> snap_vc_angle_to_compass(
    double vc_angle_deg,
    const std::optional<Vec2>& cp0,
    const std::optional<Vec2>& cp1,
    std::string* out_msg) {
    if (!std::isfinite(vc_angle_deg)) {
        if (out_msg) *out_msg = "vc_angle non-finite -> 0";
        return {0.0, true};
    }

    double norm_deg = positive_mod_360(vc_angle_deg);
    bool snapped = std::abs(norm_deg - vc_angle_deg) > 1e-9;
    std::string msg = snapped ? "vc_angle normalized to [0, 360)" : "";

    if (cp0.has_value() && cp1.has_value()) {
        double rx = cp1->x - cp0->x;
        double ry = cp1->y - cp0->y;
        double rlen = std::hypot(rx, ry);
        if (rlen >= 1e-9 && rlen <= 1e100) {
            double ux = rx / rlen;
            double uy = ry / rlen;
            double rad = norm_deg * (kPi / 180.0);
            double dot = std::max(-1.0, std::min(1.0, std::cos(rad) * ux + std::sin(rad) * uy));
            double diff_deg = std::acos(dot) * (180.0 / kPi);
            if (diff_deg > 60.0) {
                int best_idx = 0;
                double best_dot = -1e300;
                double best_circ = 360.0;
                for (int k = 0; k < 8; ++k) {
                    double cand_deg = k * 45.0;
                    double c_rad = cand_deg * (kPi / 180.0);
                    double d = std::cos(c_rad) * ux + std::sin(c_rad) * uy;
                    double circ = std::abs(positive_mod_360(cand_deg - norm_deg + 180.0) - 180.0);
                    if (d > best_dot + 1e-9 || (std::abs(d - best_dot) <= 1e-9 && circ < best_circ)) {
                        best_dot = d;
                        best_idx = k;
                        best_circ = circ;
                    }
                }
                norm_deg = best_idx * 45.0;
                snapped = true;
                char buf[128];
                std::snprintf(buf, sizeof(buf), "vc_angle deviated >60deg from start heading -> snapped to %g deg", norm_deg);
                msg = buf;
            }
        }
    }

    if (out_msg) *out_msg = msg;
    return {norm_deg, snapped};
}

FieldValidationResult validate_single_field(
    const CamProject& proj,
    const std::string& field_name,
    double raw_value,
    const std::optional<Vec2>& ref_cp0,
    const std::optional<Vec2>& ref_cp1) {
    auto finite_or = [](double val, double def, bool& ok) {
        if (!std::isfinite(val)) {
            ok = false;
            return def;
        }
        ok = true;
        return val;
    };

    bool ok = true;
    if (field_name == "vc_angle") {
        std::string msg;
        auto [val, snapped] = snap_vc_angle_to_compass(raw_value, ref_cp0, ref_cp1, &msg);
        return {val, !snapped, msg};
    }

    if (field_name == "car_type") {
        double v = finite_or(raw_value, 1.0, ok);
        int iv = clamp_int(static_cast<int>(std::llround(v)), 1, 5);
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "car_type must be 1..5" : ""};
    }

    auto check_positive = [&](double def) -> FieldValidationResult {
        double v = finite_or(raw_value, def, ok);
        if (!ok || v <= 0.0) {
            return {def, false, field_name + " <= 0 -> default"};
        }
        return {v, true, ""};
    };

    if (field_name == "dh") return check_positive(150.0);
    if (field_name == "i_total") return check_positive(37.4);
    if (field_name == "r") return check_positive(1.0);
    if (field_name == "d") return check_positive(150.0);
    if (field_name == "f") return check_positive(5.0);
    if (field_name == "gradient_force") return check_positive(16.0);

    if (field_name == "c") {
        double v = finite_or(raw_value, 20.0, ok);
        if (!ok || std::abs(v) < 1e-12) {
            return {20.0, false, "|c| < 1e-12 -> 20.0"};
        }
        return {v, true, ""};
    }

    auto check_offset = [&](double def) -> FieldValidationResult {
        double v = finite_or(raw_value, def, ok);
        return {v, ok, ok ? "" : field_name + " non-finite -> default"};
    };
    if (field_name == "driving_x") return check_offset(-18.85);
    if (field_name == "driving_y") return check_offset(-120.0);
    if (field_name == "driven_x") return check_offset(140.0);
    if (field_name == "driven_y") return check_offset(-120.0);
    if (field_name == "sensor_x") return check_offset(80.0);
    if (field_name == "sensor_y") return check_offset(0.0);

    if (field_name == "study_rate" || field_name == "smooth_rate") {
        double def = (field_name == "study_rate") ? 0.3 : 0.7;
        double v = finite_or(raw_value, def, ok);
        if (!ok || v <= 0.0 || v > 1.0) {
            double clamped = (!ok || v <= 0.0) ? def : 1.0;
            return {clamped, false, field_name + " clamped to (0, 1]"};
        }
        return {v, true, ""};
    }

    if (field_name == "control_points_num") {
        double v = finite_or(raw_value, 50.0, ok);
        int iv = ok ? clamp_int(static_cast<int>(std::llround(v)), 10, 1000) : 50;
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "control_points_num clamped to [10, 1000]" : ""};
    }

    if (field_name == "segments_num") {
        int max_segs = max_segments_for_controls(proj.control_points.size());
        double v = finite_or(raw_value, 100.0, ok);
        int iv = ok ? clamp_int(static_cast<int>(std::llround(v)), 3, max_segs) : 100;
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "segments_num clamped to [3, max]" : ""};
    }

    if (field_name == "bezier_index") {
        double v = finite_or(raw_value, 10.0, ok);
        int iv = ok ? clamp_int(static_cast<int>(std::llround(v)), 2, 1000) : 10;
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "bezier_index clamped to [2, 1000]" : ""};
    }

    if (field_name == "train_times") {
        double v = finite_or(raw_value, 500.0, ok);
        int iv = ok ? clamp_int(static_cast<int>(std::llround(v)), 1, 100000) : 500;
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "train_times clamped to [1, 100000]" : ""};
    }

    if (field_name == "disturb_gap") {
        double v = finite_or(raw_value, 100.0, ok);
        if (!ok || v < 1.0 || v > 1000.0) {
            double clamped = !ok ? 100.0 : clamp_double(v, 1.0, 1000.0, 100.0);
            return {clamped, false, "disturb_gap clamped to [1, 1000]"};
        }
        return {v, true, ""};
    }

    if (field_name == "disturb_index") {
        double v = finite_or(raw_value, 1.0, ok);
        if (!ok || v < 0.0 || v > 1000.0) {
            double clamped = !ok ? 1.0 : clamp_double(v, 0.0, 1000.0, 1.0);
            return {clamped, false, "disturb_index clamped to [0, 1000]"};
        }
        return {v, true, ""};
    }

    if (field_name == "export_type") {
        double v = finite_or(raw_value, 10.0, ok);
        int iv = ok ? clamp_int(static_cast<int>(std::llround(v)), 1, 10) : 10;
        bool changed = !ok || static_cast<double>(iv) != raw_value;
        return {static_cast<double>(iv), !changed, changed ? "export_type clamped to [1, 10]" : ""};
    }

    if (field_name.rfind("index", 0) == 0) {
        double v = finite_or(raw_value, 10.0, ok);
        if (!ok || v < 0.0) {
            return {10.0, false, "weight index < 0 -> 10"};
        }
        return {v, true, ""};
    }

    double v = finite_or(raw_value, 0.0, ok);
    return {v, ok, ok ? "" : "non-finite -> 0"};
}

std::vector<ProjectDiagnostic> lint_project(const CamProject& proj) {
    std::vector<ProjectDiagnostic> diags;
    if (!std::isfinite(proj.xmin) || !std::isfinite(proj.xmax) || proj.xmin >= proj.xmax) {
        diags.push_back({"xmin/xmax", "min>=max", "X bounds invalid (xmin >= xmax)", 1});
    }
    if (!std::isfinite(proj.ymin) || !std::isfinite(proj.ymax) || proj.ymin >= proj.ymax) {
        diags.push_back({"ymin/ymax", "min>=max", "Y bounds invalid (ymin >= ymax)", 1});
    }
    const size_t count = proj.control_points.size() >= 2 ? proj.control_points.size()
                                                        : static_cast<size_t>(std::max(2, proj.control_points_num));
    if (proj.bezier_index < 2 || static_cast<size_t>(proj.bezier_index) >= count) {
        diags.push_back({"bezier_index", "out_of_range", "Bezier index must be >= 2 and below control count", 1});
    }
    if (proj.segments_num <= 0 || count - 1 > 1199999u / static_cast<unsigned>(proj.segments_num)) {
        diags.push_back({"segments_num", "out_of_range", "Invalid route sampling count", 1});
    }
    if (!proj.gradient.empty() && proj.gradient.size() != proj.control_points.size()) {
        diags.push_back({"gradient", "len_mismatch", "Gradient size differs from control_points size", 0});
    }
    double wsum = 0.0;
    for (double w : proj.index_weights) wsum += std::max(0.0, w);
    if (wsum <= 0.0) {
        diags.push_back({"weights", "sum<=0", "Score weights sum must be positive", 1});
    }
    int active_cnt = 0;
    for (const auto& cp : proj.checkpoints) {
        if (cp.is_active()) ++active_cnt;
    }
    if (!proj.checkpoints.empty() && active_cnt < 3) {
        diags.push_back({"points", "active<3", "Fewer than 3 active checkpoints", 0});
    }
    return diags;
}

RouteParams build_route_params(const CamProject& proj) {
    RouteParams rp;
    // Project visits use the ordered sensor projections in both AI modes
    // and when fitting a route from the check-in points.
    rp.cp_match_mode = 2;
    int max_segs = max_segments_for_controls(proj.control_points.size());
    rp.segments_num = clamp_int(proj.segments_num, 3, max_segs);
    rp.bezier_index = std::max(2, proj.bezier_index);

    double rad = proj.vc_angle * (kPi / 180.0);
    double c_a = std::cos(rad);
    double s_a = std::sin(rad);
    double mag = std::hypot(c_a, s_a);
    rp.vc_vec = (mag > 0.0) ? Vec2{c_a / mag, s_a / mag} : Vec2{1.0, 0.0};

    rp.driving_offset = {proj.driving_x, proj.driving_y};
    rp.driven_offset = {proj.driven_x, proj.driven_y};
    rp.sensor_offset = {proj.sensor_x, proj.sensor_y};
    rp.extrap_order = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(std::max(1, rp.segments_num)) / static_cast<double>(std::max(1, rp.bezier_index)))));

    for (const auto& cp : proj.checkpoints) {
        if (cp.is_active()) {
            rp.active_checkpoints.push_back({cp.x, cp.y});
            rp.active_weights.push_back(clamp_int(cp.weight, 1, 10));
        }
    }

    rp.car_type = proj.car_type;
    rp.c = proj.c;
    rp.f = proj.f;
    rp.dh = proj.dh;
    rp.i_total = proj.i_total;
    rp.d = proj.d;
    rp.r = proj.r;
    return rp;
}

AiOptions build_ai_options(const CamProject& proj) {
    AiOptions opts;
    opts.prefer_short_route = true;
    opts.train_times = std::max(1, proj.train_times);
    opts.gradient_force = proj.gradient_force;
    opts.study_rate = proj.study_rate;
    opts.smooth_rate = proj.smooth_rate;
    opts.disturb_gap = proj.disturb_gap;
    opts.disturb_index = proj.disturb_index;
    opts.expo_base = proj.index_weights;
    return opts;
}

bool projects_numerically_equal(const CamProject& a, const CamProject& b) {
    return a.car_type == b.car_type &&
           a.dh == b.dh && a.i_total == b.i_total && a.c == b.c &&
           a.r == b.r && a.d == b.d && a.f == b.f &&
           a.xmin == b.xmin && a.xmax == b.xmax && a.ymin == b.ymin && a.ymax == b.ymax &&
           a.driving_x == b.driving_x && a.driving_y == b.driving_y &&
           a.driven_x == b.driven_x && a.driven_y == b.driven_y &&
           a.sensor_x == b.sensor_x && a.sensor_y == b.sensor_y &&
           a.vc_angle == b.vc_angle &&
           a.train_times == b.train_times &&
           a.control_points_num == b.control_points_num &&
           a.segments_num == b.segments_num &&
           a.bezier_index == b.bezier_index &&
           a.gradient_force == b.gradient_force &&
           a.study_rate == b.study_rate &&
           a.smooth_rate == b.smooth_rate &&
           a.disturb_gap == b.disturb_gap &&
           a.disturb_index == b.disturb_index &&
           a.export_type == b.export_type &&
           a.index_weights == b.index_weights &&
           a.control_points == b.control_points &&
           a.gradient == b.gradient &&
           a.checkpoints == b.checkpoints;
}

} // namespace cam
