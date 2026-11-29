#include "core/ai_optimizer.h"

#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/route_refinement.h"
#include "core/training_thread_tuner.h"

#include <QThread>
#include <QThreadPool>
#include <QtConcurrentRun>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <limits>

namespace cam {

namespace {

constexpr double kGuardMult = 1.001;      // _DAT_140177b00
constexpr double kGuardAdd = 2.0;         // DAT_140177a88
constexpr double kGuardEnergyMult = 1.1;  // DAT_140177aa8
constexpr double kGuardMaxCpMult = 1.5;   // DAT_140177ab0
constexpr double kEpsLen = 1e-12;
constexpr double kEpsConv = 1e-6;
constexpr double kDecayFloor = 1.01;
constexpr double kCrossDenom = 0.3;
constexpr double kDynRatio = 0.8;

int environment_workers(int logical) {
    if (const char* override_value = std::getenv("CAM_AI_WORKERS")) {
        char* end = nullptr;
        const long value = std::strtol(override_value, &end, 10);
        if (end != override_value && *end == '\0' && value > 0 && value <= logical)
            return static_cast<int>(value);
    }
    return 0;
}

std::array<double, 12> initial_denominators(const ForwardResult& seed, const AiOptions& opts) {
    auto denom = opts.denom_base;
    for (size_t i = 0; i < denom.size(); ++i) {
        if (i == 9) denom[i] = kCrossDenom;
        else if (std::isfinite(seed.terms[i])) denom[i] = std::max(denom[i], kDynRatio * seed.terms[i]);
    }
    return denom;
}

// ForwardResult + 0x140 in FUN_1400e1b10. This measures the spacing of
// the control polygon, independently of the number of samples on the route.
double control_spacing_error(const std::vector<Vec2>& points) {
    double length = 0.0;
    for (size_t i = 1; i < points.size(); ++i) length += (points[i] - points[i - 1]).norm();
    const double mean = length / static_cast<double>(points.size() - 1);
    if (mean <= 0.0) return 0.0;
    double energy = 0.0;
    for (size_t i = 1; i < points.size(); ++i) {
        const double error = (points[i] - points[i - 1]).norm() / mean - 1.0;
        energy += error * error;
    }
    return std::sqrt(energy);
}

std::vector<Vec2> laplacian_smooth_interior(const std::vector<Vec2>& pts, double alpha) {
    size_t n = pts.size();
    std::vector<Vec2> out = pts;
    if (n < 3) return out;
    double one_m = 1.0 - alpha;
    for (size_t i = 1; i + 1 < n; ++i) {
        double avg_x = 0.5 * (pts[i - 1].x + pts[i + 1].x);
        double avg_y = 0.5 * (pts[i - 1].y + pts[i + 1].y);
        out[i] = {avg_x * alpha + pts[i].x * one_m, avg_y * alpha + pts[i].y * one_m};
    }
    return out;
}

} // namespace

std::vector<Vec2> compute_unit_normals(const std::vector<Vec2>& points) {
    size_t n = points.size();
    std::vector<Vec2> normals(n, {0.0, 0.0});
    if (n < 2) return normals;
    for (size_t i = 0; i < n; ++i) {
        Vec2 dp = (i == n - 1) ? (points[n - 1] - points[n - 2]) : (points[i + 1] - points[i]);
        double l = dp.norm();
        if (l > kEpsLen) {
            normals[i] = {-dp.y / l, dp.x / l};
        }
    }
    return normals;
}

std::vector<CandidateEntry> build_candidate_table(int n) {
    std::vector<CandidateEntry> table;
    if (n <= 0) return table;
    table.reserve(static_cast<size_t>(3 * n - 2));
    for (int i = 0; i < n; ++i) table.push_back({i, 0.0});
    for (int i = 1; i < n; ++i) table.push_back({i, 1.0});
    for (int i = 1; i < n; ++i) table.push_back({i, -1.0});
    return table;
}

OptimizeResult optimize_route(
    const std::vector<Vec2>& control_points,
    const std::vector<Vec2>& gradient_init,
    const RouteParams& params,
    const AiOptions& opts,
    const std::function<void(const OptimizeProgress&)>& on_round,
    const std::atomic<bool>* cancel_flag,
    const OptimizeStopRequests* requests,
    const std::function<void(int, const std::vector<Vec2>&, const std::vector<Vec2>&, double)>& on_checkpoint) {
    size_t n = control_points.size();
    std::vector<Vec2> pts = control_points;
    std::vector<Vec2> grad = (gradient_init.size() == n)
        ? gradient_init
        : std::vector<Vec2>(n, {0.0, 0.0});

    constexpr double neg_inf = -std::numeric_limits<double>::infinity();
    if (n < 3 || opts.train_times < 1) {
        return {pts, neg_inf, params.i_total, pts, grad, 0.0, true, false, {}, OptimizeStopReason::None, grad};
    }

    RouteParams p_cur = params;
    p_cur.segments_num = std::max(1, p_cur.segments_num);
    p_cur.active_weights.resize(p_cur.active_checkpoints.size(), 10);
    if (!opts.prefer_short_route && p_cur.cp_match_mode == 6 && !p_cur.cp_match_cache) {
        RouteParams baseline = p_cur;
        baseline.cp_match_mode = 0;
        auto seed = evaluate_forward(pts, baseline);
        if (!seed.sensor_path.empty() && !seed.cp_dists.empty()) {
            auto cache = std::make_shared<CheckpointMatchCache>();
            cache->sensor_path = std::move(seed.sensor_path);
            cache->matches = {std::move(seed.matched_route_indices), std::move(seed.cp_dists),
                              std::move(seed.cp_dists_sq), std::move(seed.cp_arc_positions),
                              std::move(seed.cp_proj_points)};
            cache->read_only = true;
            p_cur.cp_match_cache = std::move(cache);
        }
    }
    int init_segs = p_cur.segments_num;

    std::optional<RouteRefinement> refinement;
    if (opts.prefer_short_route) {
        refinement.emplace(p_cur, pts);
        p_cur.segments_num = refinement->segments();
        p_cur.extrap_order = extrapolation_order(p_cur.segments_num, p_cur.bezier_index);
        p_cur.cp_match_mode = 2;
        p_cur.cp_match_cache.reset();
    }
    ForwardResult res0 = refinement ? refinement->geometry() : evaluate_forward(pts, p_cur);
    if (!res0.geometry_error.empty() || (refinement && !refinement->valid())) {
        return {pts, neg_inf, params.i_total, pts, grad, 0.0, false, false, {neg_inf},
                OptimizeStopReason::NoFiniteCandidate, grad};
    }
    auto denom = initial_denominators(res0, opts);

    double sum_cp0 = 0.0;
    size_t cnt_cp0 = 0;
    for (size_t j = 0; j < res0.cp_dists.size() && j < p_cur.active_weights.size(); ++j) {
        if (p_cur.active_weights[j] > 0 && std::isfinite(res0.cp_dists[j])) {
            sum_cp0 += res0.cp_dists[j];
            ++cnt_cp0;
        }
    }
    double mean_cp0 = (cnt_cp0 > 0) ? (sum_cp0 / static_cast<double>(cnt_cp0)) : 0.0;
    double cur_a_cp = std::max(kEpsLen, kDynRatio * mean_cp0);

    const GuardSummary guard0 = opts.guard_enable ? compute_guard_summary(res0) : GuardSummary{};
    GuardSummary accepted_guard = guard0;
    const double energy_cap = std::max(kGuardAdd + guard0.cp_dist_energy, kGuardEnergyMult * guard0.cp_dist_energy);
    const double max_cp_cap = std::max(kGuardAdd + guard0.max_cp_dist, kGuardMaxCpMult * guard0.max_cp_dist);
    std::array<double, 12> shift_pulse{};
    shift_pulse[0] = opts.disturb_index;
    std::array<double, 12> cur_expo{};
    // 0x1400fb609 scores the seed before the first round's exponent shift.
    double cur_score = compute_penalty(res0, denom, opts.expo_base, cur_a_cp, 2.0);
    double best_score = refinement ? cur_score : neg_inf;
    std::vector<Vec2> best_pts = pts;
    std::vector<Vec2> best_grad = grad;
    double i_shared = refinement ? refinement->geometry().i_total_used : p_cur.i_total;

    double step0 = std::max(1e-9, opts.gradient_force);
    double step = step0;
    double smooth_alpha = opts.smooth_rate;
    double prev_smooth_step = step0;
    bool stuck_flag = false;
    bool converged = false;
    bool cancelled = false;
    size_t unchanged_rounds = 0;
    std::vector<double> rejected_steps;
    int last_route_change = refinement ? 0 : -1;
    const auto completed_search = [&] {
        return opts.guard_enable ? unchanged_rounds >= n - 2 : refinement->completed_sweep(unchanged_rounds);
    };
    auto stop_reason = OptimizeStopReason::None;
    std::vector<double> history;
    history.reserve(static_cast<size_t>(opts.train_times) + 1);
    history.push_back(cur_score);

    auto cand_table = build_candidate_table(static_cast<int>(n));
    const size_t num_cands = cand_table.size();

    const int logical = std::max(1, QThread::idealThreadCount());
    int fixed_workers = opts.worker_threads > 0 ? opts.worker_threads : environment_workers(logical);
    // A caller-supplied writable checkpoint cache carries state from one candidate to the next.
    const bool writable_match_cache = (p_cur.cp_match_mode == 5 || p_cur.cp_match_mode == 6) &&
        p_cur.cp_match_cache && !p_cur.cp_match_cache->read_only;
    if (writable_match_cache) fixed_workers = 1;
    // The first n entries all evaluate the same moved polygon. Retain every
    // slot and its individual contribution to momentum, in native table order.
    const size_t repeated_baselines = writable_match_cache ? 0 : n - 1;
    std::vector<size_t> evaluation_order;
    evaluation_order.reserve(num_cands - repeated_baselines);
    evaluation_order.push_back(0);
    if (p_cur.car_type == 5 && !writable_match_cache) {
        // Nearby perturbations are more likely to share a prefix in the
        // roller envelope cache. Scores still use the original table slots.
        const size_t negative_begin = n + (n - 1);
        for (size_t positive = n; positive < negative_begin; ++positive) {
            evaluation_order.push_back(positive);
            evaluation_order.push_back(positive + (n - 1));
        }
    } else {
        for (size_t c = repeated_baselines + 1; c < num_cands; ++c) {
            evaluation_order.push_back(c);
        }
    }
    TrainingThreadTuner tuner(
        std::min(fixed_workers ? fixed_workers : logical, static_cast<int>(evaluation_order.size())),
        fixed_workers ? 0 : opts.train_times);
    QThreadPool pool;
    std::vector<QFuture<void>> worker_tasks;
    int last_workers = 0;

    for (int rnd = 1; rnd <= opts.train_times; ++rnd) {
        if (cancel_flag && cancel_flag->load(std::memory_order_relaxed)) {
            cancelled = true;
            break;
        }

        const double previous_ratio = i_shared;
        const auto previous_pts = pts;
        const auto previous_grad = grad;
        bool did_pulse = false;
        if (!refinement && opts.disturb_gap >= 1.0 && std::fmod(static_cast<double>(rnd), opts.disturb_gap) == 0.0) {
            std::rotate(shift_pulse.rbegin(), shift_pulse.rbegin() + 1, shift_pulse.rend());
            did_pulse = true;
        }
        for (size_t i = 0; i < 12; ++i) cur_expo[i] = opts.expo_base[i] + (refinement ? 0.0 : shift_pulse[i]);

        if (did_pulse) {
            ForwardResult res_chk = evaluate_forward_with_retry(pts, p_cur, i_shared);
            cur_score = compute_penalty(res_chk, denom, cur_expo, cur_a_cp, 2.0);
            history.back() = cur_score;
        }
        if ((rnd > 1 || did_pulse) && control_spacing_error(pts) > 2.0) smooth_alpha = opts.smooth_rate;

        if (refinement && requests && requests->at_local_optimum.load() && completed_search()) {
            stop_reason = OptimizeStopReason::AtLocalOptimum;
            break;
        }
        if (!refinement && stuck_flag && step < prev_smooth_step) {
            // The desktop wait callback is polled before smoothing a local optimum, from round 3.
            if (rnd > 2 && requests && requests->at_local_optimum.load()) {
                stop_reason = OptimizeStopReason::AtLocalOptimum;
                break;
            }
            prev_smooth_step = step;
            if (on_checkpoint) on_checkpoint(rnd, pts, grad, i_shared);
            auto smoothed = laplacian_smooth_interior(pts, smooth_alpha);
            ForwardResult res_s = evaluate_forward_with_retry(smoothed, p_cur, i_shared);
            if (!res_s.sensor_path.empty() && !p_cur.active_checkpoints.empty()) {
                smoothed.front() = smoothed.front() + (p_cur.active_checkpoints.front() - res_s.sensor_path.front());
                smoothed.back() = smoothed.back() + (p_cur.active_checkpoints.back() - res_s.sensor_path.back());
            }
            bool all_fin = std::all_of(smoothed.begin(), smoothed.end(), [](const Vec2& v) { return v.is_finite(); });
            if (all_fin) {
                pts = std::move(smoothed);
            } else {
                // 0x1400fc248 clears momentum only when the smoothed polygon is rejected.
                grad.assign(n, {0.0, 0.0});
            }

            step = std::min(step * opts.step_boost, step0);
            smooth_alpha *= opts.smooth_decay;

            ForwardResult res_dyn = evaluate_forward_with_retry(pts, p_cur, i_shared);
            if (all_fin && opts.guard_enable) accepted_guard = compute_guard_summary(res_dyn);
            double s_act = 0.0;
            size_t c_act = 0;
            for (size_t j = 0; j < res_dyn.cp_dists.size() && j < p_cur.active_weights.size(); ++j) {
                if (p_cur.active_weights[j] > 0 && std::isfinite(res_dyn.cp_dists[j])) {
                    s_act += res_dyn.cp_dists[j];
                    ++c_act;
                }
            }
            if (c_act > 0) {
                double cand_a = std::max(kEpsLen, std::min(cur_a_cp, kDynRatio * (s_act / static_cast<double>(c_act))));
                cur_a_cp = cand_a;
            }
            for (size_t i = 0; i < 12; ++i) {
                if (i == 9) {
                    double floor_c = std::max(0.1, res_dyn.terms[9]);
                    double dyn_v = std::max(opts.denom_base[9], kDynRatio * floor_c);
                    if (dyn_v < denom[9]) denom[9] = dyn_v;
                } else if (std::isfinite(res_dyn.terms[i])) {
                    double dyn_v = std::max(opts.denom_base[i], kDynRatio * res_dyn.terms[i]);
                    if (dyn_v < denom[i]) denom[i] = dyn_v;
                }
            }
            cur_score = compute_penalty(res_dyn, denom, cur_expo, cur_a_cp, 2.0);
            stuck_flag = false;
        }

        auto normals = compute_unit_normals(pts);
        std::vector<double> cand_scores(num_cands, neg_inf);
        std::vector<GuardSummary> cand_guards(opts.guard_enable ? num_cands : 0);
        const bool rank_by_visits = refinement && !opts.guard_enable;
        std::vector<VisitRank> ranks(rank_by_visits ? num_cands : 0);
        std::vector<double> candidate_ratios(num_cands, i_shared);
        const double candidate_step = step;

        std::vector<Vec2> base_moved(n);
        for (size_t j = 0; j < n; ++j) base_moved[j] = pts[j] + grad[j];

        std::atomic<size_t> next_evaluation{0};
        auto evaluate_candidates = [&] {
            std::vector<Vec2> local_cand = base_moved;
            while (!cancel_flag || !cancel_flag->load(std::memory_order_relaxed)) {
                const size_t job = next_evaluation.fetch_add(1, std::memory_order_relaxed);
                if (job >= evaluation_order.size()) break;
                const size_t c = evaluation_order[job];
                int idx = cand_table[c].index;
                double amp = cand_table[c].amplitude;
                Vec2 orig = local_cand[idx];
                if (amp != 0.0) {
                    local_cand[idx] = orig + normals[idx] * (candidate_step * amp);
                }
                if (rank_by_visits) {
                    if (c == 0) {
                        cand_scores[c] = cur_score; // Keep the accepted route if no move is feasible.
                    } else if (const auto cr = refinement->evaluate_move(local_cand, ranks[c])) {
                        cand_scores[c] = compute_penalty(*cr, denom, opts.expo_base, cur_a_cp, 2.0);
                    }
                } else {
                    const auto cr = evaluate_candidate_with_retry(local_cand, p_cur, i_shared);
                    candidate_ratios[c] = cr.i_total_used;
                    cand_scores[c] = compute_penalty(cr, denom, cur_expo, cur_a_cp, 2.0);
                    if (opts.guard_enable) cand_guards[c] = compute_guard_summary(cr);
                }
                local_cand[idx] = orig;
            }
        };

        tuner.begin_round(rnd);
        const int num_threads = tuner.workers();
        const bool measuring = tuner.measuring();
        // With zero momentum, the same step on the same accepted polygon
        // generates exactly the same candidates and uses the same bounds.
        const bool stationary_base = rank_by_visits && unchanged_rounds > 0;
        const bool known_rejection = stationary_base && !measuring &&
            std::find(rejected_steps.begin(), rejected_steps.end(), candidate_step) != rejected_steps.end();
        if (last_workers != num_threads && num_threads > 1) {
            pool.setMaxThreadCount(num_threads - 1);
            worker_tasks.reserve(num_threads - 1);
        }
        using Clock = std::chrono::steady_clock;
        const auto start = measuring ? Clock::now() : Clock::time_point{};
        if (known_rejection) {
            cand_scores.front() = cur_score;
        } else if (num_threads == 1) {
            evaluate_candidates();
        } else {
            // Start the whole team together. The coordinating thread also
            // claims candidates while the pool works through the same queue.
            std::exception_ptr error;
            try {
                for (int i = 1; i < num_threads; ++i)
                    worker_tasks.push_back(QtConcurrent::run(&pool, evaluate_candidates));
                evaluate_candidates();
            } catch (...) {
                error = std::current_exception();
            }
            for (auto& task : worker_tasks) {
                try {
                    task.waitForFinished();
                } catch (...) {
                    if (!error) error = std::current_exception();
                }
            }
            worker_tasks.clear();
            if (error) std::rethrow_exception(error);
        }

        if (cancel_flag && cancel_flag->load(std::memory_order_relaxed)) {
            cancelled = true;
            pts = previous_pts;
            grad = previous_grad;
            break;
        }

        if (measuring) tuner.record(std::chrono::duration<double>(Clock::now() - start).count(), p_cur.segments_num);
        const size_t baseline_end = repeated_baselines + 1;
        std::fill(cand_scores.begin() + 1, cand_scores.begin() + baseline_end, cand_scores.front());
        std::fill(candidate_ratios.begin() + 1, candidate_ratios.begin() + baseline_end, candidate_ratios.front());
        if (opts.guard_enable)
            std::fill(cand_guards.begin() + 1, cand_guards.begin() + baseline_end, cand_guards.front());
        for (double val : candidate_ratios) {
            if (val > i_shared) i_shared = val;
        }

        std::vector<size_t> valid_indices;
        valid_indices.reserve(num_cands);
        for (size_t k = 0; k < num_cands; ++k) {
            if (std::isfinite(cand_scores[k])) valid_indices.push_back(k);
        }
        if (valid_indices.empty()) {
            i_shared = previous_ratio;
            stop_reason = OptimizeStopReason::NoFiniteCandidate;
            pts = previous_pts;
            grad = previous_grad;
            break;
        }

        size_t best_cand_idx = *std::max_element(valid_indices.begin(), valid_indices.end(),
            [&](size_t a, size_t b) { return cand_scores[a] < cand_scores[b]; });

        const size_t unconstrained_best = best_cand_idx;
        if (rank_by_visits) {
            const auto best_rank = std::min_element(valid_indices.begin(), valid_indices.end(),
                [&](size_t a, size_t b) { return ranks[a] < ranks[b]; });
            if (std::isfinite(ranks[*best_rank].worst_mm)) best_cand_idx = *best_rank;
        }
        bool guard_rejected = false;
        if (opts.guard_enable) {
            auto guard_ratio = [&](const GuardSummary& gs) {
                return gs.steer_d2_rms / std::max(1e-12, guard0.steer_d2_rms) +
                       gs.steer_d1_rms / std::max(1e-12, guard0.steer_d1_rms) +
                       gs.max_cp_dist / std::max(1e-12, guard0.max_cp_dist) +
                       gs.cp_dist_energy / std::max(1e-12, guard0.cp_dist_energy) +
                       gs.profile_radius_cv / std::max(1e-12, guard0.profile_radius_cv);
            };
            double limit = guard_ratio(accepted_guard) * kGuardMult;
            bool found_guarded = false;
            size_t best_guarded = best_cand_idx;
            double best_guarded_sc = neg_inf;
            for (size_t k : valid_indices) {
                const GuardSummary& gs = cand_guards[k];
                if (gs.cp_dist_energy <= energy_cap &&
                    gs.max_cp_dist <= max_cp_cap &&
                    guard_ratio(gs) <= limit &&
                    cand_scores[k] > best_guarded_sc) {
                    best_guarded_sc = cand_scores[k];
                    best_guarded = k;
                    found_guarded = true;
                }
            }
            if (found_guarded) best_cand_idx = best_guarded;
            else {
                guard_rejected = true;
                cand_scores[best_cand_idx] = cur_score;
                cand_guards[best_cand_idx] = compute_guard_summary(
                    evaluate_forward_with_retry(pts, p_cur, previous_ratio));
            }
        }

        if (!refinement) {
            std::vector<Vec2> acc_disp(n, {0.0, 0.0});
            double gain_total = 0.0;
            for (size_t c_idx = 0; c_idx < num_cands; ++c_idx) {
                if (opts.guard_enable && best_cand_idx != unconstrained_best &&
                    !(cand_guards[c_idx].cp_dist_energy <= energy_cap &&
                      cand_guards[c_idx].max_cp_dist <= max_cp_cap)) continue;
                double gain = cand_scores[c_idx] - cur_score;
                if (gain > 0.0 && std::isfinite(gain)) {
                    const size_t di = static_cast<size_t>(cand_table[c_idx].index);
                    const Vec2 perturbation = (normals[di] * step) * cand_table[c_idx].amplitude;
                    for (size_t j = 0; j < n; ++j) {
                        const Vec2 displacement = j == di ? grad[j] + perturbation : grad[j];
                        acc_disp[j].x += displacement.x * gain;
                        acc_disp[j].y += displacement.y * gain;
                    }
                    gain_total += gain;
                }
            }

            if (gain_total <= 0.0) {
                double keep = 1.0 - opts.study_rate;
                for (auto& g : grad) {
                    g.x *= keep;
                    g.y *= keep;
                }
                stuck_flag = true;
                step /= std::max(kDecayFloor, opts.step_shrink);
                if (opts.early_stop && step <= kEpsConv) {
                    converged = true;
                    pts = previous_pts;
                    grad = previous_grad;
                    break;
                }
            } else if (guard_rejected) {
                step /= std::max(kDecayFloor, opts.step_shrink);
            } else {
                double sr = opts.study_rate;
                double one_m = 1.0 - sr;
                for (size_t j = 0; j < n; ++j) {
                    double mean_dx = acc_disp[j].x / gain_total;
                    double mean_dy = acc_disp[j].y / gain_total;
                    grad[j].x = mean_dx * sr + grad[j].x * one_m;
                    grad[j].y = mean_dy * sr + grad[j].y * one_m;
                }
            }
        }

        if (!guard_rejected) {
            pts = std::move(base_moved);
            const auto chosen = cand_table[best_cand_idx];
            pts[chosen.index] = pts[chosen.index] + normals[chosen.index] * (candidate_step * chosen.amplitude);
        }
        cur_score = cand_scores[best_cand_idx];
        double candidate_best_score = cur_score;
        if (refinement) {
            // Smoothing, momentum and a weight pulse all propose geometry. Only
            // an accepted route may seed the next round or reach a checkpoint.
            if (guard_rejected || (rank_by_visits && !std::isfinite(ranks[best_cand_idx].worst_mm))) pts.clear();
            const VisitRank move_rank = rank_by_visits ? ranks[best_cand_idx] : VisitRank{};
            pts = refinement->choose(previous_pts, std::move(pts), rnd, !opts.guard_enable, move_rank,
                                     unchanged_rounds, cancel_flag);
            if (cancel_flag && cancel_flag->load(std::memory_order_relaxed)) {
                pts = previous_pts;
                grad = previous_grad;
                i_shared = previous_ratio;
                cancelled = true;
                break;
            }
            stuck_flag = pts == previous_pts;
            if (!stuck_flag) {
                rejected_steps.clear();
            } else if (stationary_base && !measuring && !known_rejection && !std::isfinite(move_rank.worst_mm)) {
                rejected_steps.push_back(candidate_step);
            }
            unchanged_rounds = stuck_flag ? unchanged_rounds + 1 : 0;
            for (size_t j = 0; j < n; ++j) grad[j] = (pts[j] - previous_pts[j]) * opts.study_rate;
            step = stuck_flag ? candidate_step / std::max(kDecayFloor, opts.step_shrink)
                              : std::min(step0, candidate_step * std::max(1.0, opts.step_boost));
            if (step < kEpsConv) step = step0;
            i_shared = refinement->geometry().i_total_used;
            p_cur.i_total = i_shared;
            cur_score = compute_penalty(refinement->geometry(), denom, opts.expo_base, cur_a_cp, 2.0);
            if (opts.guard_enable) accepted_guard = compute_guard_summary(refinement->geometry());
            candidate_best_score = cur_score;
        } else if (i_shared > p_cur.i_total) {
            p_cur.i_total = i_shared;
            const auto forward = evaluate_forward(pts, p_cur);
            cur_score = compute_penalty(forward, denom, cur_expo, cur_a_cp, 2.0);
        }
        const auto finite_point = [](const Vec2& point) { return point.is_finite(); };
        if (!std::isfinite(cur_score) || !std::isfinite(candidate_best_score) ||
            !std::all_of(pts.begin(), pts.end(), finite_point) ||
            !std::all_of(grad.begin(), grad.end(), finite_point)) {
            pts = previous_pts;
            grad = previous_grad;
            i_shared = previous_ratio;
            stop_reason = OptimizeStopReason::NoFiniteCandidate;
            break;
        }
        if (opts.guard_enable && !refinement) accepted_guard = cand_guards[best_cand_idx];
        if (refinement && !stuck_flag) last_route_change = rnd;
        const bool improved = candidate_best_score > best_score;
        if (improved) {
            best_score = candidate_best_score;
            best_pts = pts;
            best_grad = grad;
        }

        const double reported_score = refinement ? candidate_best_score : cur_score;
        history.push_back(reported_score);
        last_workers = num_threads;
        if (on_checkpoint && (improved || (opts.log_interval > 0 && rnd % opts.log_interval == 0) ||
            (refinement && (rnd == opts.train_times || (requests && requests->after_round.load()))))) {
            on_checkpoint(rnd, pts, grad, i_shared);
        }
        const int round_segments = refinement ? refinement->segments() : p_cur.segments_num;
        if (!refinement) {
            const int next_segs = std::max(1, static_cast<int>(std::llround(
                static_cast<double>(init_segs) * (std::log10(static_cast<double>(rnd)) + 1.0))));
            p_cur.segments_num = next_segs;
            p_cur.extrap_order = extrapolation_order(next_segs, p_cur.bezier_index, 0.5);
        }
        if (on_round) {
            double max_move = 0.0;
            for (size_t j = 0; j < n; ++j) max_move = std::max(max_move, (pts[j] - previous_pts[j]).norm());
            on_round({rnd, opts.train_times, reported_score, best_score, step, i_shared,
                      best_pts, grad, pts, round_segments, max_move, num_threads, measuring, refinement.has_value(),
                      last_route_change, refinement ? refinement->worst_visit_mm() : std::numeric_limits<double>::quiet_NaN()});
        }
        if (requests && requests->after_round.load()) {
            stop_reason = OptimizeStopReason::AfterRound;
            break;
        }
        if (refinement && opts.early_stop && completed_search() && candidate_step <= kEpsConv * opts.step_shrink) {
            converged = true;
            break;
        }
    }

    const double resume_step = std::min(step0, prev_smooth_step * opts.step_boost);
    return {
        std::move(best_pts),
        best_score,
        i_shared,
        std::move(pts),
        std::move(grad),
        step,
        converged,
        cancelled,
        std::move(history),
        stop_reason,
        std::move(best_grad),
        refinement ? refinement->segments() : p_cur.segments_num,
        resume_step,
        opts.smooth_rate * (resume_step / step0),
        last_workers,
        last_route_change,
        refinement ? refinement->worst_visit_mm() : std::numeric_limits<double>::quiet_NaN()
    };
}

} // namespace cam
