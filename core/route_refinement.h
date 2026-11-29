#pragma once

#include "core/types.h"
#include <atomic>

namespace cam {

int short_route_segments(int requested, size_t controls);
double route_total_turn(const std::vector<Vec2>& path);

// Check proposed routes on the same sensor sampling grid throughout training.
class RouteRefinement {
public:
    RouteRefinement(RouteParams params, const std::vector<Vec2>& initial);
    bool valid() const { return !limits_.empty(); }
    int segments() const { return params_.segments_num; }
    const ForwardResult& geometry() const { return accepted_; }
    bool completed_sweep(size_t unchanged_rounds) const;
    std::optional<ForwardResult> evaluate_move(const std::vector<Vec2>& proposal) const;
    std::vector<Vec2> choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                             size_t round, bool try_shortcuts, double candidate_length,
                             size_t unchanged_rounds = 0, const std::atomic<bool>* cancel = nullptr);

private:
    struct VerificationGrid {
        RouteParams params;
        std::vector<double> limits;
        double tolerance = 0.0;
        double pressure_limit = 0.0;
        int crossings = 0;
    };
    std::optional<ForwardResult> evaluate(const std::vector<Vec2>& proposal, bool repair,
                                          double& turn, bool& improves_coverage,
                                          ForwardResult* verified = nullptr) const;
    bool accept(const std::vector<Vec2>& proposal, bool repair, double max_length);
    std::vector<Vec2> coupled_descent(const std::vector<Vec2>& current, double max_length,
                                      size_t knots, const std::atomic<bool>* cancel);
    std::vector<Vec2> straighten(const std::vector<Vec2>& controls, size_t round) const;
    void fit_visits(std::vector<Vec2>& controls, bool repair) const;
    RouteParams params_;
    std::optional<VerificationGrid> verification_;
    ForwardResult accepted_;
    std::vector<double> limits_;
    double checkpoint_tolerance_ = 0.0;
    double turning_ = 0.0;
    double pressure_limit_ = 0.0;
    std::vector<size_t> resolutions_;
    size_t shortcut_cycle_ = 0;
    size_t tried_resolutions_ = 0;
    bool expanded_search_ = false;
};

} // namespace cam
