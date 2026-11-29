#pragma once

#include "core/types.h"

namespace cam {

int short_route_segments(int requested, size_t controls);

// Check proposed routes on the same sensor sampling grid throughout training.
class RouteRefinement {
public:
    RouteRefinement(RouteParams params, const std::vector<Vec2>& initial);
    bool valid() const { return !limits_.empty(); }
    int segments() const { return params_.segments_num; }
    const ForwardResult& geometry() const { return accepted_; }
    std::optional<ForwardResult> evaluate_move(const std::vector<Vec2>& proposal) const;
    std::vector<Vec2> choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                             size_t round, bool try_shortcuts, double candidate_length);

private:
    std::optional<ForwardResult> evaluate(const std::vector<Vec2>& proposal, bool repair,
                                          double& turn, bool& improves_coverage) const;
    bool accept(const std::vector<Vec2>& proposal, bool repair, double max_length);
    std::vector<Vec2> straighten(const std::vector<Vec2>& controls, size_t round) const;
    RouteParams params_;
    ForwardResult accepted_;
    std::vector<double> limits_;
    double checkpoint_tolerance_ = 0.0;
    double turning_ = 0.0;
    double pressure_limit_ = 0.0;
};

} // namespace cam
