#include "core/app_controller.h"
#include "core/ai_optimizer.h"
#include "core/curve.h"
#include "core/forward_scoring.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace cam {

void AppState::append_log(const std::string& line) {
    logs.push_back(line);
    if (logs.size() > 500) {
        logs.erase(logs.begin(), logs.begin() + static_cast<std::ptrdiff_t>(logs.size() - 500));
    }
}

void prepare_ai_training(CamProject& project) {
    if (project.segments_num > 10) project.segments_num = 5;
    if (project.gradient_force >= 10) return;
    const double smooth = project.gradient_force > 0
        ? std::round((project.smooth_rate / project.gradient_force) * 64 * 10) / 10 : 0.7;
    project.smooth_rate = std::isfinite(smooth) && smooth > 0 ? std::min(0.7, smooth) : 0.7;
    project.gradient_force = 16;
}

void save_undo_snapshot(AppState& state) {
    state.undo.valid = true;
    state.undo.project = state.project;
    state.undo.forward_result = state.forward_result;
    state.undo.has_valid_forward = state.has_valid_forward;
    state.undo.reverse_stale = state.reverse_stale;
    state.undo.route_created_from_checkpoints = state.route_created_from_checkpoints;
}

bool apply_undo(AppState& state) {
    if (!state.undo.valid || !state.undo.project.has_value()) {
        return false;
    }
    state.project = *state.undo.project;
    state.route_created_from_checkpoints = state.undo.route_created_from_checkpoints;
    state.forward_result = state.undo.forward_result;
    state.has_valid_forward = state.undo.has_valid_forward;
    state.reverse_result.reset();
    state.reverse_stale = false;

    const size_t n_rows = (state.edit_mode == 1)
        ? state.project.control_points.size()
        : state.project.checkpoints.size();
    state.selected_row_1based = std::min(
        state.selected_row_1based,
        std::max(1, static_cast<int>(n_rows)));
    state.undo.valid = false;
    state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
    state.append_log("已撤销上一步操作");
    return true;
}

ParamRouteAction route_parameter_edit(
    AppState& state,
    const std::string& field_name,
    double raw_value,
    std::string* out_validation_msg,
    const std::function<void(AppState&)>& on_debounced_reverse) {
    if (state.ai_running) {
        if (out_validation_msg) {
            *out_validation_msg = "AI 优化运行中，暂不可修改参数";
        }
        return ParamRouteAction::BlockedAiRunning;
    }

    std::vector<Vec2> active_pts;
    for (const auto& cp : state.project.checkpoints) {
        if (cp.is_active()) {
            active_pts.emplace_back(cp.x, cp.y);
            if (active_pts.size() >= 2) break;
        }
    }
    std::optional<Vec2> ref0;
    std::optional<Vec2> ref1;
    if (active_pts.size() >= 2) {
        ref0 = active_pts[0];
        ref1 = active_pts[1];
    }

    const FieldValidationResult vres = validate_single_field(
        state.project, field_name, raw_value, ref0, ref1);
    if (out_validation_msg) {
        *out_validation_msg = vres.message;
    }

    if (field_name == "control_points_num") {
        const int target = static_cast<int>(std::llround(vres.value));
        auto& project = state.project;
        if (project.control_points.size() >= 2 && project.control_points.size() != static_cast<size_t>(target)) {
            const Vec2 direction = build_route_params(project).vc_vec;
            auto points = resample_control_points(project.control_points, target, direction);
            auto gradient = project.gradient.empty() ? std::vector<Vec2>(target)
                                                     : resample_control_points(project.gradient, target, direction);
            if (points.size() != static_cast<size_t>(target) || gradient.size() != points.size()) {
                if (out_validation_msg) *out_validation_msg = "控制点重采样失败，保留原路线";
                return ParamRouteAction::InvalidField;
            }
            for (auto* row : {&points, &gradient}) {
                for (auto& p : *row) {
                    if (!std::isfinite(p.x)) p.x = 0;
                    if (!std::isfinite(p.y)) p.y = 0;
                }
            }
            save_undo_snapshot(state);
            state.route_created_from_checkpoints = false;
            project.control_points = std::move(points);
            project.gradient = std::move(gradient);
            project.control_points_num = target;
            if (project.bezier_index >= target) project.bezier_index = std::clamp(target - 1, 2, 10);
            state.reverse_stale = true;
            ++state.reverse_epoch;
            if (state.view_mode == 1) {
                state.dirty = !projects_numerically_equal(project, state.baseline_project);
                if (on_debounced_reverse) on_debounced_reverse(state);
                return ParamRouteAction::ScheduledReverseRefresh;
            }
            state.forward_result = evaluate_project_forward(project);
            state.dirty = !projects_numerically_equal(project, state.baseline_project);
            state.has_valid_forward = !state.forward_result->front_route.empty();
            return ParamRouteAction::RecalculatedForward;
        }
        const int old_val = state.project.control_points_num;
        const int new_val = static_cast<int>(std::llround(vres.value));
        if (new_val == old_val) {
            return ParamRouteAction::Unchanged;
        }
        state.project.control_points_num = new_val;
        state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
        return ParamRouteAction::UpdatedDeferredUntilRouteInit;
    }

    static const std::unordered_set<std::string> kBucketA = {
        "car_type", "dh", "i_total", "c", "r", "d", "f",
        "driving_x", "driving_y", "driven_x", "driven_y",
        "sensor_x", "sensor_y", "vc_angle",
        "segments_num", "bezier_index"
    };
    static const std::unordered_set<std::string> kBucketB = {
        "train_times", "gradient_force", "study_rate",
        "smooth_rate", "disturb_gap", "disturb_index"
    };
    static const std::unordered_set<std::string> kBucketD = {
        "xmin", "xmax", "ymin", "ymax", "export_type"
    };

    if (kBucketA.count(field_name)) {
        bool changed = false;
        auto set_int = [&](int& target) {
            int nv = static_cast<int>(std::llround(vres.value));
            if (nv != target) {
                target = nv;
                changed = true;
            }
        };
        auto set_dbl = [&](double& target) {
            if (vres.value != target) {
                target = vres.value;
                changed = true;
            }
        };

        if (field_name == "car_type") set_int(state.project.car_type);
        else if (field_name == "dh") set_dbl(state.project.dh);
        else if (field_name == "i_total") set_dbl(state.project.i_total);
        else if (field_name == "c") set_dbl(state.project.c);
        else if (field_name == "r") set_dbl(state.project.r);
        else if (field_name == "d") set_dbl(state.project.d);
        else if (field_name == "f") set_dbl(state.project.f);
        else if (field_name == "driving_x") set_dbl(state.project.driving_x);
        else if (field_name == "driving_y") set_dbl(state.project.driving_y);
        else if (field_name == "driven_x") set_dbl(state.project.driven_x);
        else if (field_name == "driven_y") set_dbl(state.project.driven_y);
        else if (field_name == "sensor_x") set_dbl(state.project.sensor_x);
        else if (field_name == "sensor_y") set_dbl(state.project.sensor_y);
        else if (field_name == "vc_angle") set_dbl(state.project.vc_angle);
        else if (field_name == "segments_num") set_int(state.project.segments_num);
        else if (field_name == "bezier_index") set_int(state.project.bezier_index);

        if (!changed) {
            return ParamRouteAction::Unchanged;
        }
        if (state.view_mode == 1) {
            state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
            state.reverse_stale = true;
            ++state.reverse_epoch;
            if (on_debounced_reverse) {
                on_debounced_reverse(state);
            }
            return ParamRouteAction::ScheduledReverseRefresh;
        }

        if (state.project.control_points.size() >= 2) {
            ForwardResult fwd = evaluate_project_forward(state.project);
            state.has_valid_forward = !fwd.front_route.empty();
            state.forward_result = std::move(fwd);
        }
        state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
        return ParamRouteAction::RecalculatedForward;
    }

    if (kBucketB.count(field_name)) {
        bool changed = false;
        if (field_name == "train_times") {
            int nv = static_cast<int>(std::llround(vres.value));
            if (nv != state.project.train_times) {
                state.project.train_times = nv;
                changed = true;
            }
        } else {
            double* target = nullptr;
            if (field_name == "gradient_force") target = &state.project.gradient_force;
            else if (field_name == "study_rate") target = &state.project.study_rate;
            else if (field_name == "smooth_rate") target = &state.project.smooth_rate;
            else if (field_name == "disturb_gap") target = &state.project.disturb_gap;
            else if (field_name == "disturb_index") target = &state.project.disturb_index;
            if (target && *target != vres.value) {
                *target = vres.value;
                changed = true;
            }
        }
        if (!changed) return ParamRouteAction::Unchanged;
        state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
        return ParamRouteAction::UpdatedAiHyperparam;
    }

    if (field_name.rfind("index", 0) == 0) {
        try {
            int idx = std::stoi(field_name.substr(5)) - 1;
            if (idx >= 0 && idx < 12) {
                if (state.project.index_weights[static_cast<size_t>(idx)] == vres.value) {
                    return ParamRouteAction::Unchanged;
                }
                state.project.index_weights[static_cast<size_t>(idx)] = vres.value;
                state.custom_weights_dirty = true;
                state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
                return ParamRouteAction::UpdatedWeightIndex;
            }
        } catch (...) {
        }
        return ParamRouteAction::InvalidField;
    }

    if (kBucketD.count(field_name)) {
        bool changed = false;
        if (field_name == "export_type") {
            int nv = static_cast<int>(std::llround(vres.value));
            if (nv != state.project.export_type) {
                state.project.export_type = nv;
                changed = true;
            }
        } else {
            double* target = nullptr;
            if (field_name == "xmin") target = &state.project.xmin;
            else if (field_name == "xmax") target = &state.project.xmax;
            else if (field_name == "ymin") target = &state.project.ymin;
            else if (field_name == "ymax") target = &state.project.ymax;
            if (target && *target != vres.value) {
                *target = vres.value;
                changed = true;
            }
        }
        if (!changed) return ParamRouteAction::Unchanged;
        state.dirty = !projects_numerically_equal(state.project, state.baseline_project);
        return ParamRouteAction::UpdatedViewOnly;
    }

    return ParamRouteAction::InvalidField;
}

std::optional<ForwardResult> handle_ai_progress_tick(
    AppState& state,
    const OptimizeProgress& progress) {
    state.project.control_points = progress.current_control;
    state.project.gradient = progress.current_gradient;
    state.project.i_total = std::max(state.project.i_total, progress.i_total_shared);
    state.dirty = true;

    CamProject preview_proj = state.project;
    preview_proj.segments_num = std::clamp(progress.segments_num, 3, 80);
    RouteParams params = build_route_params(preview_proj);
    if (progress.ordered_checkpoints) params.cp_match_mode = 2;
    ForwardResult preview_fwd = evaluate_forward_with_retry(preview_proj.control_points, params);

    if (preview_fwd.i_total_used > state.project.i_total) {
        state.project.i_total = preview_fwd.i_total_used;
    }

    if (preview_fwd.front_route.empty()) {
        return std::nullopt;
    }
    return preview_fwd;
}

bool apply_async_reverse_completion(
    AppState& state,
    int request_epoch,
    const ReverseAutoDenseResult& result) {
    if (request_epoch != state.reverse_epoch) {
        return false;
    }
    state.reverse_stale = false;
    state.reverse_result = result;
    if (result.ok && result.project_used.has_value()) {
        if (result.project_used->i_total > state.project.i_total) {
            state.project.i_total = result.project_used->i_total;
        }
    }
    return true;
}

} // namespace cam
