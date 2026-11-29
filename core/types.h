#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace cam {

inline constexpr double kPi = 3.14159265358979323846;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator*(double s) const { return {x * s, y * s}; }

    double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    double cross(const Vec2& o) const { return x * o.y - y * o.x; }
    double norm() const { return std::hypot(x, y); }
    double norm2() const { return x * x + y * y; }
    bool is_finite() const { return std::isfinite(x) && std::isfinite(y); }
    bool operator==(const Vec2& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Vec2& o) const { return !(*this == o); }
};

inline Vec2 operator*(double s, const Vec2& v) { return {v.x * s, v.y * s}; }

struct Checkpoint {
    double x = 0.0;
    double y = 0.0;
    bool enabled = true;
    int weight = 10;
    std::string name;
    int order = 0;

    bool is_active() const { return enabled && weight > 0; }
    bool operator==(const Checkpoint& o) const {
        return x == o.x && y == o.y && enabled == o.enabled && weight == o.weight && name == o.name;
    }
};

inline constexpr std::array<double, 12> DEFAULT_B2_WEIGHTS = {
    2.0, 5.0, 8.0, 5.0, 4.0, 5.0,
    5.0, 8.0, 5.0, 10.0, 5.0, 10.0
};

struct CamProject {
    std::string schema = "cam-project/v1";
    std::string app_version = "3.2.1";

    int car_type = 1;
    double dh = 150.0;
    double i_total = 37.4;
    double c = 20.0;
    double r = 1.0;
    double d = 150.0;
    double f = 5.0;

    double xmin = 0.0;
    double xmax = 6000.0;
    double ymin = 0.0;
    double ymax = 6000.0;

    double driving_x = -18.85;
    double driving_y = -120.0;
    double driven_x = 140.0;
    double driven_y = -120.0;
    double sensor_x = 80.0;
    double sensor_y = 0.0;
    double vc_angle = 0.0;

    int train_times = 500;
    int control_points_num = 50;
    int segments_num = 100;
    int bezier_index = 10;
    double gradient_force = 16.0;
    double study_rate = 0.3;
    double smooth_rate = 0.7;
    double disturb_gap = 100.0;
    double disturb_index = 1.0;
    int export_type = 10;

    std::array<double, 12> index_weights = DEFAULT_B2_WEIGHTS;
    std::string ai_score_schema = "b2";
    int64_t saved_at_utc = 0;
    int64_t last_seen_utc = 0;
    std::string package_id;

    std::vector<Vec2> control_points;
    std::vector<Vec2> gradient;
    std::vector<Checkpoint> checkpoints;
    bool encrypted_cam_package = false;
};

struct CheckpointMatchCache;

struct RouteParams {
    int segments_num = 100;
    int bezier_index = 10;
    Vec2 vc_vec{1.0, 0.0};
    Vec2 driving_offset{-18.85, -120.0};
    Vec2 driven_offset{140.0, -120.0};
    Vec2 sensor_offset{80.0, 0.0};
    int extrap_order = 1;
    std::vector<Vec2> active_checkpoints;
    std::vector<int> active_weights;
    int car_type = 1;
    double c = 20.0;
    double f = 4.0;
    double dh = 100.0;
    double i_total = 37.4;
    double d = 80.0;
    double r = 1.5;

    bool compute_full_metrics = true;
    bool auto_bump_i_total = false;
    bool arclength_max_mode = true;
    bool cp_point_to_line_mode = false;
    bool full_crossing_check = true;
    int cp_match_mode = 0;
    double cp_match_band_mm = 0.0;
    std::shared_ptr<CheckpointMatchCache> cp_match_cache;
};

struct AiOptions {
    int train_times = 500;
    double gradient_force = 16.0;
    double study_rate = 0.3;
    double smooth_rate = 0.7;
    double disturb_gap = 100.0;
    double disturb_index = 1.0;
    std::array<double, 12> expo_base = DEFAULT_B2_WEIGHTS;

    // Exact binary defaults extracted from 0x1401610c0 (decompiled/data/ai-options-defaults.bin)
    std::array<double, 12> denom_base = {
        1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6,
        1e-6, 1e-6, 1e-6, 0.1, 1e-9, 1e-9
    };
    double smooth_decay = 0.8;
    double step_boost = 8.0;
    double step_shrink = 2.0;
    int worker_threads = 0;
    int log_interval = 20;
    bool guard_enable = false;
    bool early_stop = false;
    bool prefer_short_route = false;
};

struct GuardSummary {
    double cp_dist_energy = 0.0;
    double max_cp_dist = 0.0;
    double steer_d1_rms = 0.0;
    double steer_d2_rms = 0.0;
    double profile_radius_cv = 0.0;
};

struct ForwardResult {
    double cp_dist_energy = 0.0;
    double max_cp_dist = 0.0;
    double steer_rms_deg = 0.0;
    double steer_max_abs_deg = 0.0;
    double max_pressure_angle_deg = std::numeric_limits<double>::quiet_NaN();
    double steer_d1_rms = 0.0;
    double steer_d2_rms = 0.0;
    double curvature_max = 0.0;
    double curvature_rms = 0.0;
    double driving_arc_max_mm = 0.0;
    double driving_arc_rms_mm = 0.0;
    int crossing_count = 0;
    double arclength_term = 0.0;
    double i_needed = 0.0;
    double i_total_used = 0.0;

    std::array<double, 12> terms{};

    std::vector<int> matched_route_indices;
    std::vector<double> cp_dists;
    std::vector<double> cp_dists_sq;
    std::vector<double> cp_arc_positions;
    std::vector<Vec2> cp_proj_points;
    std::vector<int> active_weights;

    std::vector<Vec2> front_route;
    std::vector<Vec2> rear_center;
    std::vector<Vec2> driving_wheel;
    std::vector<Vec2> driven_wheel;
    std::vector<Vec2> sensor_path;
    std::vector<double> steer_rad;
    std::vector<double> push_mm;
    std::vector<double> cum_driving_arc_mm;
    std::vector<double> push_closed_mm;
    std::vector<double> arc_closed_mm;
    std::vector<Vec2> theo_cam;
    std::vector<Vec2> actual_cam;
    std::vector<int> crossing_flags;
    std::string geometry_error;
};

struct ReverseResult {
    std::vector<Vec2> front_route;
    std::vector<Vec2> rear_center;
    std::vector<Vec2> driving_wheel;
    std::vector<Vec2> driven_wheel;
    std::vector<Vec2> sensor_path;
    std::vector<double> steer_rad;
    std::vector<double> cum_driving_arc_mm;
    std::vector<Vec2> cam_profile;
    double d = 0.0;
};

struct SimOptions {
    bool strict_acos_unwrap = false;
    bool force_last_two_pi = false;
    double steer_min_rad = 1e-6;
    bool sin_clamp = true;
    double cross_sin_eps = 0.0;
    double min_icr_radius = 0.0;
    double i_total_override = 0.0;
};

struct ReverseAutoDenseResult {
    bool ok = false;
    std::string error_message;
    std::optional<CamProject> project_used;
    std::optional<ForwardResult> forward_used;
    ReverseResult reverse_result;
    int used_segments_num = 0;
    bool was_auto_densified = false;
    bool used_cached_steer = false;
    std::vector<double> cam_theta_rad;
};

struct FieldValidationResult {
    double value = 0.0;
    bool accepted_as_entered = true;
    std::string message;
};

struct ProjectDiagnostic {
    std::string field;
    std::string detail;
    std::string message;
    int severity = 0; // 0 = warning, 1 = error
};

int max_segments_for_controls(size_t num_control_points);
std::vector<std::string> validate_project(CamProject& proj);
std::pair<double, bool> snap_vc_angle_to_compass(
    double vc_angle_deg,
    const std::optional<Vec2>& cp0 = std::nullopt,
    const std::optional<Vec2>& cp1 = std::nullopt,
    std::string* out_msg = nullptr);
FieldValidationResult validate_single_field(
    const CamProject& proj,
    const std::string& field_name,
    double raw_value,
    const std::optional<Vec2>& ref_cp0 = std::nullopt,
    const std::optional<Vec2>& ref_cp1 = std::nullopt);
std::vector<ProjectDiagnostic> lint_project(const CamProject& proj);
RouteParams build_route_params(const CamProject& proj);
AiOptions build_ai_options(const CamProject& proj);
bool projects_numerically_equal(const CamProject& a, const CamProject& b);

} // namespace cam
