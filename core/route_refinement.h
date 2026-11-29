#pragma once

#include "core/reverse_export.h"
#include <compare>
#include <functional>

namespace cam {

class TrainingWorkers;

int short_route_segments(int requested, size_t controls);
// Twelve native penalties plus directional steering peaks, pressure, turning,
// front curvature, wheel step lengths and roller radius variation.
using RouteMeasures = std::array<double, 21>;
RouteMeasures route_measures(const ForwardResult& geometry);

struct VisitRank {
    double worst_mm = std::numeric_limits<double>::infinity();
    double rms_mm = std::numeric_limits<double>::infinity();
    double travel_mm = std::numeric_limits<double>::infinity();
    auto operator<=>(const VisitRank&) const = default;
};

struct RouteLimits {
    explicit RouteLimits(const ForwardResult& seed);
    bool permits(const ForwardResult& geometry) const;
    void tighten(const ForwardResult& geometry);
    std::vector<double> visits;
    RouteMeasures measures;
    double ratio;
};

// Compare like-for-like geometry on each sampling grid throughout training.
class RouteRefinement {
public:
    RouteRefinement(RouteParams params, const std::vector<Vec2>& initial);
    bool valid() const { return limits_.has_value(); }
    double worst_visit_mm() const { return accepted_rank_.worst_mm; }
    int segments() const { return params_.segments_num; }
    const ForwardResult& geometry() const { return accepted_; }
    bool completed_sweep(size_t unchanged_rounds) const;
    std::optional<ForwardResult> evaluate_move(const std::vector<Vec2>& proposal, VisitRank& rank) const;
    std::vector<Vec2> choose(const std::vector<Vec2>& current, std::vector<Vec2> candidate,
                             size_t round, bool try_shortcuts, VisitRank candidate_rank,
                             size_t unchanged_rounds = 0, TrainingWorkers* workers = nullptr,
                             const std::function<bool()>& interrupted = {},
                             const std::function<void(int)>& on_joint_search = {});

private:
    struct VerificationGrid {
        RouteParams params;
        RouteLimits limits;
    };
    std::optional<ForwardResult> evaluate(const std::vector<Vec2>& proposal, VisitRank& rank,
                                          ForwardResult* verified, RouteTracking* tracking) const;
    bool accept(const std::vector<Vec2>& proposal, VisitRank best_alternative);
    std::vector<Vec2> coupled_descent(const std::vector<Vec2>& current, VisitRank best_alternative,
                                      size_t knots, TrainingWorkers* workers, const std::function<bool()>& interrupted);
    std::vector<Vec2> straighten(const std::vector<Vec2>& controls, size_t round) const;
    void fit_visits(std::vector<Vec2>& controls) const;
    RouteParams params_;
    std::optional<VerificationGrid> verification_;
    ForwardResult accepted_;
    std::optional<RouteLimits> limits_;
    RouteTracking tracking_limits_;
    VisitRank accepted_rank_;
    std::vector<size_t> resolutions_;
    size_t shortcut_cycle_ = 0;
    size_t tried_resolutions_ = 0;
    bool expanded_search_ = false;
};

} // namespace cam
