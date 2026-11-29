#pragma once

#include "core/types.h"
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace cam {

struct RouteInitResult {
    bool ok = false;
    std::string message;
    bool vc_angle_snapped = false;
    std::vector<Vec2> control_points;
    std::vector<double> pass1_cp_dists;
    std::vector<double> pass2_cp_dists;
};

Vec2 sensor_world_offset(const Vec2& direction, const Vec2& sensor_offset);

std::vector<Vec2> apply_sensor_offset_backshift(
    const std::vector<Vec2>& control_points,
    const Vec2& vc_dir,
    const Vec2& sensor_offset);

RouteInitResult create_control_points_from_checkpoints(CamProject& proj);

int insert_point(CamProject& proj, int edit_mode, int selected_row_1based);

struct DeletePointResult {
    bool ok = false;
    int new_selected_row = 1;
    std::string message;
};

DeletePointResult delete_point(CamProject& proj, int edit_mode, int selected_row_1based);

enum class CheckpointCommitAction {
    Unchanged,
    RecalcForwardOnly,
    RebuildRoute
};

CheckpointCommitAction smart_commit_checkpoints(
    const std::vector<Checkpoint>& old_checkpoints,
    const CamProject& new_proj,
    const std::vector<Vec2>& prev_sensor_path);

class ControlPointDragSession {
public:
    explicit ControlPointDragSession(CamProject& proj, const ForwardResult* prev_fwd = nullptr);

    bool begin(int drag_idx, double x, double y);
    bool move(double x, double y);
    std::pair<bool, std::string> commit();
    void rollback();

    bool is_active() const { return active_; }
    int drag_index() const { return drag_index_; }
    Vec2 candidate_pos() const { return candidate_pos_; }
    const std::optional<ForwardResult>& preview_forward() const { return preview_fwd_; }
    const std::optional<CamProject>& last_undo_project() const { return last_undo_proj_; }

private:
    Vec2 clamp_bounds(double x, double y) const;
    bool run_preview(const Vec2& pos);

    CamProject& proj_;
    std::optional<CamProject> saved_proj_;
    std::optional<ForwardResult> saved_fwd_;
    int drag_index_ = -1;
    bool active_ = false;
    Vec2 candidate_pos_;
    std::optional<ForwardResult> preview_fwd_;
    std::optional<CamProject> last_undo_proj_;
};

struct CarPartDragResult {
    bool ok = false;
    std::optional<ForwardResult> forward;
    std::string message;
};

CarPartDragResult commit_car_part_drag(
    CamProject& proj,
    int part,
    double new_x,
    double new_y,
    int restore_segments_num = 0);

void reset_default_weights(CamProject& proj);

} // namespace cam
