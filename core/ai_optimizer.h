#pragma once

#include "core/types.h"
#include <atomic>
#include <functional>
#include <utility>
#include <vector>

namespace cam {

struct CandidateEntry {
    int index = 0;
    double amplitude = 0.0;
};

struct OptimizeStopRequests {
    std::atomic<bool> after_round{false};
    std::atomic<bool> at_local_optimum{false};
};

enum class OptimizeStopReason { None, AfterRound, AtLocalOptimum, NoFiniteCandidate };

struct OptimizeResult {
    std::vector<Vec2> best_control;
    double best_score = 0.0;
    double best_i_total = 0.0;
    std::vector<Vec2> final_control;
    std::vector<Vec2> final_gradient;
    double final_step = 0.0;
    bool converged = false;
    bool cancelled = false;
    std::vector<double> score_history;
    OptimizeStopReason stop_reason = OptimizeStopReason::None;
    std::vector<Vec2> best_gradient;
    int final_segments = 0;
    double resume_step = 0.0;
    double resume_smooth_rate = 0.0;
    int last_worker_threads = 0;
    int last_route_change = -1; // 0 is the seed, -1 is the native score search.
    double worst_visit_mm = std::numeric_limits<double>::quiet_NaN();
};

struct OptimizeProgress {
    int round = 0;
    int total_rounds = 0;
    double current_score = 0.0;
    double best_score = 0.0;
    double step = 0.0;
    double i_total_shared = 0.0;
    std::vector<Vec2> best_control;
    std::vector<Vec2> current_gradient;
    std::vector<Vec2> current_control;
    int segments_num = 0;
    double max_control_move = 0.0;
    int worker_threads = 0;
    bool measuring_threads = false;
    bool ordered_checkpoints = false;
    int last_route_change = -1;
    double worst_visit_mm = std::numeric_limits<double>::quiet_NaN();
};

std::vector<Vec2> compute_unit_normals(const std::vector<Vec2>& points);
std::vector<CandidateEntry> build_candidate_table(int n);

OptimizeResult optimize_route(
    const std::vector<Vec2>& control_points,
    const std::vector<Vec2>& gradient_init,
    const RouteParams& params,
    const AiOptions& opts,
    const std::function<void(const OptimizeProgress&)>& on_round = nullptr,
    const std::atomic<bool>* cancel_flag = nullptr,
    const OptimizeStopRequests* requests = nullptr,
    const std::function<void(int, const std::vector<Vec2>&, const std::vector<Vec2>&, double)>& on_checkpoint = {},
    const std::function<void(int)>& on_joint_search = {});

} // namespace cam
