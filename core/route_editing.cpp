#include "core/route_editing.h"

#include "core/curve.h"
#include "core/forward_scoring.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace cam {

namespace {

double dist_point_to_polyline(const Vec2& p, const std::vector<Vec2>& poly) {
    if (poly.empty()) return std::numeric_limits<double>::infinity();
    if (poly.size() == 1) return (p - poly[0]).norm();
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i + 1 < poly.size(); ++i) {
        Vec2 ab = poly[i + 1] - poly[i];
        double seg_sq = ab.norm2();
        Vec2 q = poly[i];
        if (seg_sq > 1e-18) {
            double t = std::max(0.0, std::min(1.0, (p - poly[i]).dot(ab) / seg_sq));
            q = poly[i] + ab * t;
        }
        best = std::min(best, (p - q).norm());
    }
    return best;
}

} // namespace

Vec2 sensor_world_offset(const Vec2& direction, const Vec2& sensor_offset) {
    return {
        direction.y * sensor_offset.x + direction.x * sensor_offset.y,
        -direction.x * sensor_offset.x + direction.y * sensor_offset.y
    };
}

std::vector<Vec2> apply_sensor_offset_backshift(
    const std::vector<Vec2>& control_points,
    const Vec2& vc_dir,
    const Vec2& sensor_offset) {
    size_t m = control_points.size();
    if (m <= 1) return control_points;

    std::vector<Vec2> out = control_points;
    double vlen = vc_dir.norm();
    Vec2 s_dir = (vlen >= 1e-12) ? Vec2{vc_dir.x / vlen, vc_dir.y / vlen} : Vec2{1.0, 0.0};

    Vec2 e_raw = out[m - 1] - out[m - 2];
    double elen = e_raw.norm();
    Vec2 e_dir = (elen >= 1e-12) ? Vec2{e_raw.x / elen, e_raw.y / elen} : e_raw;

    Vec2 off_start = sensor_world_offset(s_dir, sensor_offset);
    Vec2 off_end = sensor_world_offset(e_dir, sensor_offset);
    double denom = static_cast<double>(m - 1);
    for (size_t k = 0; k < m; ++k) {
        double u = static_cast<double>(k) / denom;
        double omt = 1.0 - u;
        out[k].x -= omt * off_start.x + u * off_end.x;
        out[k].y -= omt * off_start.y + u * off_end.y;
    }
    return out;
}

RouteInitResult create_control_points_from_checkpoints(CamProject& proj) {
    RouteInitResult res;
    std::vector<Vec2> active;
    for (const auto& cp : proj.checkpoints) {
        if (cp.is_active()) active.push_back({cp.x, cp.y});
    }
    size_t m = active.size();
    if (m < 3) {
        res.message = "At least 3 active checkpoints are required to create a route";
        return res;
    }

    auto [new_angle, snapped] = snap_vc_angle_to_compass(proj.vc_angle, active[0], active[1]);
    double rad = new_angle * (kPi / 180.0);
    Vec2 vc_dir{std::cos(rad), std::sin(rad)};
    Vec2 sensor_off{proj.sensor_x, proj.sensor_y};
    int target_n = std::max(10, proj.control_points_num);

    std::vector<Vec2> ctrl1 = apply_sensor_offset_backshift(
        resample_control_points(active, target_n, vc_dir), vc_dir, sensor_off);

    CamProject tmp = proj;
    tmp.vc_angle = new_angle;
    tmp.control_points = ctrl1;
    tmp.gradient.assign(ctrl1.size(), {0.0, 0.0});
    RouteParams p1 = build_route_params(tmp);
    ForwardResult fwd1 = evaluate_forward_with_retry(ctrl1, p1);
    if (!fwd1.geometry_error.empty()) {
        res.message = fwd1.geometry_error;
        return res;
    }
    res.pass1_cp_dists = fwd1.cp_dists;

    std::vector<Vec2> ctrl2;
    if (fwd1.cp_dists.size() >= m) {
        std::vector<Vec2> adj;
        adj.reserve(m);
        adj.push_back(active.front());
        for (size_t i = 1; i + 1 < m; ++i) {
            const Vec2& p_prev = active[i - 1];
            const Vec2& p_cur = active[i];
            const Vec2& p_next = active[i + 1];
            double cx = p_next.x - p_prev.x;
            double cy = p_next.y - p_prev.y;
            double clen = std::max(1e-12, std::hypot(cx, cy));
            double ux = cx / clen, uy = cy / clen;
            double proj_t = (p_cur.x - p_prev.x) * ux + (p_cur.y - p_prev.y) * uy;
            double px = p_prev.x + ux * proj_t;
            double py = p_prev.y + uy * proj_t;
            double dx = p_cur.x - px, dy = p_cur.y - py;
            double plen = 1e-12;
            if (std::abs(dx) > 1e12 || std::abs(dy) > 1e12) {
                dx = 0.0;
                dy = 0.0;
            } else {
                plen = std::max(1e-12, std::hypot(dx, dy));
            }
            double scale = 1.0 + fwd1.cp_dists[i] / plen;
            if (std::abs(scale) <= 1e12) {
                dx *= scale;
                dy *= scale;
            }
            adj.push_back({px + dx, py + dy});
        }
        adj.push_back(active.back());
        ctrl2 = apply_sensor_offset_backshift(
            resample_control_points(adj, target_n, vc_dir), vc_dir, sensor_off);
    } else {
        ctrl2 = std::move(ctrl1);
    }

    ForwardResult fwd2 = evaluate_forward_with_retry(ctrl2, p1);
    if (fwd2.front_route.empty()) {
        res.message = fwd2.geometry_error.empty() ? "无法从打卡点生成有效路线" : fwd2.geometry_error;
        return res;
    }
    proj.vc_angle = new_angle;
    res.vc_angle_snapped = snapped;
    proj.control_points = ctrl2;
    proj.gradient.assign(ctrl2.size(), {0.0, 0.0});
    res.pass2_cp_dists = fwd2.cp_dists;
    res.control_points = std::move(ctrl2);
    res.ok = true;
    res.message = "Created control points from checkpoints (2-pass compensated)";
    return res;
}

int insert_point(CamProject& proj, int edit_mode, int selected_row_1based) {
    if (edit_mode == 1) {
        auto& pts = proj.control_points;
        int n = static_cast<int>(pts.size());
        int row = std::max(1, std::min(n + 1, selected_row_1based));
        int idx = row - 1;
        Vec2 new_pt{0.0, 0.0};
        if (n == 1) new_pt = pts[0];
        else if (n >= 2) {
            if (idx >= n) new_pt = {2.0 * pts[n - 1].x - pts[n - 2].x, 2.0 * pts[n - 1].y - pts[n - 2].y};
            else if (idx == 0) new_pt = {2.0 * pts[0].x - pts[1].x, 2.0 * pts[0].y - pts[1].y};
            else new_pt = {0.5 * (pts[idx - 1].x + pts[idx].x), 0.5 * (pts[idx - 1].y + pts[idx].y)};
        }
        bool grad_synced = (static_cast<int>(proj.gradient.size()) == n);
        pts.insert(pts.begin() + idx, new_pt);
        if (grad_synced) proj.gradient.insert(proj.gradient.begin() + idx, Vec2{0.0, 0.0});
        return idx + 1;
    }

    auto& cps = proj.checkpoints;
    int n = static_cast<int>(cps.size());
    int row = std::max(1, std::min(n + 1, selected_row_1based));
    int idx = row - 1;
    Vec2 new_pt{0.0, 0.0};
    if (n >= 2) {
        if (idx >= n) new_pt = {2.0 * cps[n - 1].x - cps[n - 2].x, 2.0 * cps[n - 1].y - cps[n - 2].y};
        else if (idx == 0) new_pt = {2.0 * cps[0].x - cps[1].x, 2.0 * cps[0].y - cps[1].y};
        else new_pt = {0.5 * (cps[idx - 1].x + cps[idx].x), 0.5 * (cps[idx - 1].y + cps[idx].y)};
    }
    Checkpoint inserted;
    inserted.x = new_pt.x;
    inserted.y = new_pt.y;
    inserted.enabled = true;
    inserted.weight = 10;
    cps.insert(cps.begin() + idx, inserted);
    for (size_t k = 0; k < cps.size(); ++k) cps[k].order = static_cast<int>(k) + 1;
    return idx + 1;
}

DeletePointResult delete_point(CamProject& proj, int edit_mode, int selected_row_1based) {
    if (edit_mode == 1) {
        int n = static_cast<int>(proj.control_points.size());
        if (n == 0) return {false, selected_row_1based, "No control points to delete"};
        if (n <= proj.bezier_index + 1) {
            return {false, selected_row_1based,
                "Control point count cannot be less than " + std::to_string(proj.bezier_index + 2)};
        }
        int row = std::max(1, std::min(n, selected_row_1based));
        int idx = row - 1;
        bool grad_synced = (static_cast<int>(proj.gradient.size()) == n);
        proj.control_points.erase(proj.control_points.begin() + idx);
        if (grad_synced) proj.gradient.erase(proj.gradient.begin() + idx);
        int new_row = std::min(row, std::max(1, n - 1));
        return {true, new_row, "Deleted control point #" + std::to_string(row)};
    }

    int n = static_cast<int>(proj.checkpoints.size());
    if (n == 0) return {false, selected_row_1based, "No checkpoints to delete"};
    int active_cnt = 0;
    for (const auto& cp : proj.checkpoints) {
        if (cp.is_active()) ++active_cnt;
    }
    if (active_cnt <= 3) {
        return {false, selected_row_1based, "At least 3 active checkpoints must remain"};
    }
    int row = std::max(1, std::min(n, selected_row_1based));
    int idx = row - 1;
    proj.checkpoints.erase(proj.checkpoints.begin() + idx);
    for (size_t k = 0; k < proj.checkpoints.size(); ++k) proj.checkpoints[k].order = static_cast<int>(k) + 1;
    int new_row = std::min(row, std::max(1, n - 1));
    return {true, new_row, "Deleted checkpoint #" + std::to_string(row)};
}

CheckpointCommitAction smart_commit_checkpoints(
    const std::vector<Checkpoint>& old_checkpoints,
    const CamProject& new_proj,
    const std::vector<Vec2>& prev_sensor_path) {
    const auto& new_cps = new_proj.checkpoints;
    if (old_checkpoints == new_cps) return CheckpointCommitAction::Unchanged;

    size_t n_max = std::max(old_checkpoints.size(), new_cps.size());
    std::vector<Vec2> newly_enabled;
    bool removed_active = false;

    for (size_t i = 0; i < n_max; ++i) {
        bool old_act = (i < old_checkpoints.size()) && old_checkpoints[i].is_active();
        bool new_act = (i < new_cps.size()) && new_cps[i].is_active();
        if (old_act && !new_act) {
            removed_active = true;
        } else if (new_act && !old_act) {
            newly_enabled.push_back({new_cps[i].x, new_cps[i].y});
        } else if (old_act && new_act) {
            if (old_checkpoints[i].x != new_cps[i].x || old_checkpoints[i].y != new_cps[i].y) {
                newly_enabled.push_back({new_cps[i].x, new_cps[i].y});
            }
        }
    }

    if (removed_active || new_proj.control_points.size() < 2 || prev_sensor_path.empty()) {
        return CheckpointCommitAction::RebuildRoute;
    }
    if (newly_enabled.empty()) {
        return CheckpointCommitAction::RecalcForwardOnly;
    }

    double max_dist = 0.0;
    for (const auto& pt : newly_enabled) {
        max_dist = std::max(max_dist, dist_point_to_polyline(pt, prev_sensor_path));
    }
    return (max_dist <= 10.0) ? CheckpointCommitAction::RecalcForwardOnly : CheckpointCommitAction::RebuildRoute;
}

ControlPointDragSession::ControlPointDragSession(CamProject& proj, const ForwardResult* prev_fwd)
    : proj_(proj) {
    if (prev_fwd) saved_fwd_ = *prev_fwd;
}

Vec2 ControlPointDragSession::clamp_bounds(double x, double y) const {
    return {
        std::min(proj_.xmax, std::max(proj_.xmin, x)),
        std::min(proj_.ymax, std::max(proj_.ymin, y))
    };
}

bool ControlPointDragSession::run_preview(const Vec2& pos) {
    CamProject tmp = proj_;
    tmp.segments_num = 3;
    tmp.control_points[drag_index_] = pos;
    RouteParams rp = build_route_params(tmp);
    ForwardResult fwd = evaluate_forward_with_retry(tmp.control_points, rp);
    if (fwd.front_route.empty()) return false;
    preview_fwd_ = std::move(fwd);
    return true;
}

bool ControlPointDragSession::begin(int drag_idx, double x, double y) {
    if (drag_idx < 0 || drag_idx >= static_cast<int>(proj_.control_points.size())) return false;
    if (!std::isfinite(x) || !std::isfinite(y)) return false;

    saved_proj_ = proj_;
    drag_index_ = drag_idx;
    active_ = true;
    proj_.segments_num = 3;
    candidate_pos_ = clamp_bounds(x, y);
    if (!run_preview(candidate_pos_)) {
        rollback();
        return false;
    }
    return true;
}

bool ControlPointDragSession::move(double x, double y) {
    if (!active_ || !std::isfinite(x) || !std::isfinite(y)) return false;
    Vec2 clamped = clamp_bounds(x, y);
    if (clamped == candidate_pos_) return true;
    if (!run_preview(clamped)) return false;
    candidate_pos_ = clamped;
    return true;
}

std::pair<bool, std::string> ControlPointDragSession::commit() {
    if (!active_) return {false, "没有正在拖动的控制点"};
    int idx = drag_index_;
    auto& pts = proj_.control_points;
    Vec2 pos = candidate_pos_;

    if (idx - 1 >= 0 && (pos - pts[idx - 1]).norm() < 1e-6) {
        rollback();
        return {false, "拖动提交失败：控制点与相邻点重合"};
    }
    if (idx + 1 < static_cast<int>(pts.size()) && (pos - pts[idx + 1]).norm() < 1e-6) {
        rollback();
        return {false, "拖动提交失败：控制点与相邻点重合"};
    }

    pts[idx] = pos;
    if (proj_.gradient.size() == pts.size()) {
        proj_.gradient[idx] = {0.0, 0.0};
    } else {
        proj_.gradient.assign(pts.size(), {0.0, 0.0});
    }

    RouteParams rp = build_route_params(proj_);
    ForwardResult fwd = evaluate_forward_with_retry(pts, rp);
    if (fwd.front_route.empty()) {
        rollback();
        return {false, "拖动提交失败：路线为空，已回滚"};
    }

    last_undo_proj_ = saved_proj_;
    preview_fwd_ = std::move(fwd);
    active_ = false;
    drag_index_ = -1;
    char buf[128];
    std::snprintf(buf, sizeof(buf), "拖动完成：第 %d 个控制点 -> (%.10g, %.10g)，Segments 已降为 3",
                  idx + 1, pos.x, pos.y);
    return {true, buf};
}

void ControlPointDragSession::rollback() {
    if (saved_proj_.has_value()) {
        proj_ = *saved_proj_;
    }
    active_ = false;
    drag_index_ = -1;
}

CarPartDragResult commit_car_part_drag(
    CamProject& proj,
    int part,
    double new_x,
    double new_y,
    int restore_segments_num) {
    CamProject saved = proj;
    if (!std::isfinite(new_x) || !std::isfinite(new_y)) {
        return {false, std::nullopt, "拖动已取消：坐标无效"};
    }
    if (part == 1) {
        proj.driving_x = new_x;
        proj.driving_y = std::min(0.0, new_y);
    } else if (part == 2) {
        proj.driven_x = new_x;
        proj.driven_y = new_y;
    } else if (part == 3) {
        proj.sensor_x = new_x;
        proj.sensor_y = new_y;
    } else {
        return {false, std::nullopt, "拖动已取消：未知车体部件"};
    }

    if (restore_segments_num > 0) proj.segments_num = restore_segments_num;
    RouteParams rp = build_route_params(proj);
    ForwardResult fwd = evaluate_forward_with_retry(proj.control_points, rp);
    if (fwd.front_route.empty()) {
        proj = std::move(saved);
        return {false, std::nullopt, "拖动提交失败：路线为空，已回滚"};
    }
    const char* name = part == 1 ? "主动轮" : part == 2 ? "从动轮" : "传感器";
    char buf[128];
    std::snprintf(buf, sizeof(buf), "拖动完成：%s -> (%.10g, %.10g)", name, new_x,
                  part == 1 ? proj.driving_y : new_y);
    return {true, std::move(fwd), buf};
}

void reset_default_weights(CamProject& proj) {
    proj.index_weights = DEFAULT_B2_WEIGHTS;
    proj.ai_score_schema = "b2";
}

} // namespace cam
