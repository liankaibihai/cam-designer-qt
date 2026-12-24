#pragma once

#include "core/types.h"
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace cam {

struct OptimizeProgress;

struct TrainingSummary {
    int64_t elapsed_ms = 0;
    std::string status;
};

struct UndoSnapshot {
    bool valid = false;
    std::optional<CamProject> project;
    std::optional<ForwardResult> forward_result;
    bool has_valid_forward = false;
    bool reverse_stale = false;
    bool route_created_from_checkpoints = false;
    TrainingSummary training;
};

struct AppState {
    CamProject project;
    CamProject baseline_project;
    std::string project_path;
    std::string project_stem = "untitled";
    bool dirty = false;
    bool route_created_from_checkpoints = false;
    bool custom_weights_dirty = false;

    int edit_mode = 0;           // 0 = Checkpoints, 1 = Control Points
    int selected_row_1based = 1; // 1-based row highlight
    int view_mode = 0;           // 0 = Forward view, 1 = Reverse simulation view

    bool has_valid_forward = false;
    std::optional<ForwardResult> forward_result;

    int reverse_epoch = 0;
    bool reverse_stale = false;
    std::optional<ReverseAutoDenseResult> reverse_result;
    int saved_segments_before_drag = 0;

    bool ai_running = false;
    bool ai_cancel_requested = false;
    TrainingSummary training;
    UndoSnapshot undo;
    std::vector<std::string> logs;

    void append_log(const std::string& line);
};

enum class ParamRouteAction {
    BlockedAiRunning,
    Unchanged,
    InvalidField,
    UpdatedDeferredUntilRouteInit,
    ScheduledReverseRefresh,
    RecalculatedForward,
    UpdatedAiHyperparam,
    UpdatedWeightIndex,
    UpdatedViewOnly
};

void prepare_ai_training(CamProject& project);
void save_undo_snapshot(AppState& state);
bool apply_undo(AppState& state);

ParamRouteAction route_parameter_edit(
    AppState& state,
    const std::string& field_name,
    double raw_value,
    std::string* out_validation_msg = nullptr,
    const std::function<void(AppState&)>& on_debounced_reverse = nullptr);

std::optional<ForwardResult> handle_ai_progress_tick(
    AppState& state,
    const OptimizeProgress& progress);

bool apply_async_reverse_completion(
    AppState& state,
    int request_epoch,
    const ReverseAutoDenseResult& result);

} // namespace cam
