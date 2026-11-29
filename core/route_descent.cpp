#include "core/route_refinement.h"

#include "core/forward_scoring.h"
#include "core/training_workers.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace cam {
namespace {

// A pair of coordinates at each knot moves several neighbouring controls.
// The launch position stays fixed. The last knot can compensate for the
// change of sensor orientation at the finish.
std::vector<Vec2> move_controls(const std::vector<Vec2>& controls, const std::vector<double>& step) {
    auto moved = controls;
    const size_t knots = step.size() / 2;
    const auto offset = [&](size_t k) {
        return k == 0 ? Vec2{} : Vec2{step[2 * k - 2], step[2 * k - 1]};
    };
    for (size_t i = 1; i < controls.size(); ++i) {
        const double u = static_cast<double>(i * knots) / static_cast<double>(controls.size() - 1);
        const auto left = std::min(static_cast<size_t>(u), knots - 1);
        const double t = u - static_cast<double>(left);
        moved[i] = controls[i] + (offset(left) * (1.0 - t) + offset(left + 1) * t);
    }
    return moved;
}

struct Measurement {
    std::vector<Vec2> miss; // Ordered vectors from target centres to sensor hits, in mm.
    double length;   // driving-wheel travel, mm
    std::vector<double> metrics; // Dimensionless, scaled to each grid's current bounds.
};

bool append_grid(Measurement& m, const ForwardResult& f, const std::vector<Vec2>& targets, const RouteLimits& limits) {
    if (!f.geometry_error.empty() || f.cp_proj_points.size() != targets.size() ||
        !std::isfinite(f.max_pressure_angle_deg)) return false;
    for (size_t k = 0; k < targets.size(); ++k) {
        const auto miss = f.cp_proj_points[k] - targets[k];
        if (!miss.is_finite()) return false;
        m.miss.push_back(miss);
    }
    if (f.steer_rad.empty() || f.cum_driving_arc_mm.empty()) return false;
    const auto values = route_measures(f);
    for (size_t k = 0; k < values.size(); ++k) {
        if (!std::isfinite(values[k])) return false;
        // Intersection counts are discrete. They are checked on the actual cam.
        if (k != 9) m.metrics.push_back(values[k] / std::max(1e-12, limits.measures[k]));
    }
    return true;
}

double dot(const std::vector<double>& a, const std::vector<double>& b) {
    return std::inner_product(a.begin(), a.end(), b.begin(), 0.0);
}

double largest_displacement(const std::vector<double>& step) {
    double largest = 0.0;
    for (size_t j = 0; j < step.size(); j += 2) {
        const double length = std::hypot(step[j], step[j + 1]);
        if (!std::isfinite(length)) return std::numeric_limits<double>::infinity();
        largest = std::max(largest, length);
    }
    return largest;
}

struct LocalModel {
    LocalModel(size_t checkpoints, size_t metrics, size_t dimensions)
        : hits(checkpoints, std::vector<Vec2>(dimensions)),
          length(dimensions), slopes(metrics, std::vector<double>(dimensions)) {}

    std::vector<std::vector<Vec2>> hits;
    std::vector<double> length;
    std::vector<std::vector<double>> slopes;

    struct FixedCoordinate {
        size_t visit;
        bool x_axis;
        std::vector<double> row, unit;
        double slope;
    };
    std::vector<FixedCoordinate> pins;

    void preserve_pins(std::vector<double>& direction) const {
        for (const auto& pin : pins) {
            const double projection = dot(direction, pin.unit);
            for (size_t j = 0; j < direction.size(); ++j) direction[j] -= projection * pin.unit[j];
        }
    }

    void pin_exact_visits(const std::vector<double>& limits) {
        // At an exact hit the distance has no unique gradient. Pin independent
        // components of the sensor position first, using Gram-Schmidt. On a
        // smooth interior segment only the normal component is independent.
        for (size_t k = 0; k < hits.size(); ++k) {
            if (limits[k] > 1e-7) continue;
            std::array<std::vector<double>, 2> rows;
            for (const auto v : hits[k]) { rows[0].push_back(v.x); rows[1].push_back(v.y); }
            const bool x_first = dot(rows[0], rows[0]) >= dot(rows[1], rows[1]);
            const auto& major = rows[x_first ? 0 : 1];
            const double threshold = std::max(1e-10, 0.01 * std::sqrt(dot(major, major)));
            for (bool x_axis : {x_first, !x_first}) {
                auto& row = rows[x_axis ? 0 : 1];
                auto unit = row;
                preserve_pins(unit);
                const double slope = std::sqrt(dot(unit, unit));
                if (!(slope > threshold)) continue;
                for (double& x : unit) x /= slope;
                pins.push_back({k, x_axis, std::move(row), std::move(unit), slope});
            }
        }
    }

    // A direction that improves all responsive quantities can leave a corner
    // where projecting the target gradient lands exactly on several limits.
    std::vector<double> common_gradient(const Measurement& at, const std::vector<double>& limits) const {
        std::vector<std::vector<double>> normals;
        auto add = [&](std::vector<double> normal) {
            preserve_pins(normal);
            const double magnitude = std::sqrt(dot(normal, normal));
            if (!(magnitude > 1e-10)) return;
            for (double& x : normal) x /= magnitude;
            normals.push_back(std::move(normal));
        };
        for (size_t k = 0; k < hits.size(); ++k) {
            if (limits[k] <= 1e-7 || at.miss[k].norm() <= 1e-7) continue;
            std::vector<double> row(length.size());
            for (size_t j = 0; j < row.size(); ++j) row[j] = at.miss[k].dot(hits[k][j]);
            add(std::move(row));
        }
        for (const auto& slope : slopes) add(slope);
        if (normals.empty()) return {};
        // Find a point in the convex hull whose dot product with every normal
        // is positive. Its negative is a common descent direction.
        auto centre = normals.front();
        for (int pass = 0; pass < 3000; ++pass) {
            const auto* nearest = &normals.front();
            double smallest = dot(centre, *nearest);
            for (const auto& row : normals) {
                const double alignment = dot(centre, row);
                if (alignment < smallest) { smallest = alignment; nearest = &row; }
            }
            const double squared = dot(centre, centre);
            if (smallest >= 0.25 * squared && squared > 1e-20) return centre;
            if (squared <= 1e-20) break;
            const double fraction = (squared - smallest) / (squared + 1.0 - 2.0 * smallest);
            for (size_t j = 0; j < centre.size(); ++j) centre[j] += fraction * ((*nearest)[j] - centre[j]);
        }
        return {};
    }

    void remove_excess(std::vector<double>& step, const std::vector<double>& normal, double excess) const {
        if (excess <= 0.0) return;
        auto direction = normal;
        preserve_pins(direction);
        const double norm2 = dot(direction, direction);
        if (norm2 < 1e-20) return;
        const double factor = excess / norm2;
        for (size_t j = 0; j < step.size(); ++j) step[j] -= direction[j] * factor;
    }

    void project(std::vector<double>& step, const Measurement& at, const std::vector<double>& limits,
                 const std::vector<double>& goals) const {
        for (const auto& pin : pins) {
            const auto miss = at.miss[pin.visit];
            const double error = (pin.x_axis ? miss.x : miss.y) + dot(pin.row, step);
            for (size_t j = 0; j < step.size(); ++j) step[j] -= (error / pin.slope) * pin.unit[j];
        }
        std::vector<double> normal(step.size());
        for (int pass = 0; pass < 180; ++pass) {
            for (size_t k = 0; k < hits.size(); ++k) {
                if (limits[k] <= 1e-7) continue;
                Vec2 miss = at.miss[k];
                for (size_t j = 0; j < step.size(); ++j) miss = miss + hits[k][j] * step[j];
                const double distance = miss.norm();
                const double excess = distance - limits[k];
                if (excess <= 0.0) continue;
                for (size_t j = 0; j < step.size(); ++j) normal[j] = miss.dot(hits[k][j]) / distance;
                remove_excess(step, normal, excess);
            }
            for (size_t k = 0; k < slopes.size(); ++k)
                remove_excess(step, slopes[k], at.metrics[k] + dot(slopes[k], step) - goals[k]);
        }
    }
};

} // namespace

std::vector<Vec2> RouteRefinement::coupled_descent(const std::vector<Vec2>& current, VisitRank best_alternative,
                                                  size_t knots, TrainingWorkers* workers, const std::function<bool()>& interrupted) {
    const auto stopping = [&] { return interrupted && interrupted(); };
    const auto run_jobs = [&](size_t count, const auto& job) {
        if (workers) workers->for_each(count, job);
        else for (size_t j = 0; j < count; ++j) job(j);
    };
    const double spacing = accepted_.cum_driving_arc_mm.back() / static_cast<double>(current.size() - 1);
    if (!(spacing > 0.0) || !std::isfinite(spacing)) return {};
    const size_t dimensions = 2 * knots;
    auto targets = limits_->visits;
    if (verification_)
        targets.insert(targets.end(), verification_->limits.visits.begin(), verification_->limits.visits.end());
    auto sample = [&](const std::vector<Vec2>& points) -> std::optional<Measurement> {
        const auto f = evaluate_forward_with_retry(points, params_, accepted_.i_total_used);
        if (f.cum_driving_arc_mm.empty()) return {};
        Measurement measured{{}, f.cum_driving_arc_mm.back(), {}};
        if (!std::isfinite(measured.length) || !append_grid(measured, f, params_.active_checkpoints, *limits_)) return {};
        if (verification_) {
            const auto fine = evaluate_forward_with_retry(points, verification_->params, accepted_.i_total_used);
            if (!append_grid(measured, fine, params_.active_checkpoints, verification_->limits)) return {};
        }
        const auto traced = dense_route_tracking(points, params_, f, false);
        if (!traced) return {};
        measured.miss.insert(measured.miss.end(), traced->offsets.begin(), traced->offsets.end());
        measured.metrics.push_back(traced->closure_mm.first);
        measured.metrics.push_back(traced->closure_mm.second);
        return measured;
    };
    const auto start = sample(current);
    if (!start) return {};
    const size_t forward_visits = targets.size();
    for (size_t i = forward_visits; i < start->miss.size(); ++i)
        targets.push_back(tracking_limits_.visits[i - forward_visits]);
    auto goals = start->metrics;
    LocalModel model(targets.size(), goals.size(), dimensions);
    // Central differences over a small fraction of the control spacing are
    // less sensitive to a change of roller contact than a one-sided probe.
    const double h = std::max(1e-6, spacing / 4096.0);
    std::atomic<bool> invalid_probe{false};
    // Each worker writes a different column. Build the model completely
    // before forming a direction or changing the accepted route.
    run_jobs(dimensions, [&](size_t j) {
        if (stopping() || invalid_probe.load(std::memory_order_relaxed)) return;
        std::vector<double> probe(dimensions);
        probe[j] = h;
        const auto plus = sample(move_controls(current, probe));
        if (stopping()) return;
        probe[j] = -h;
        const auto minus = sample(move_controls(current, probe));
        if (!plus || !minus) {
            invalid_probe.store(true, std::memory_order_relaxed);
            return;
        }
        for (size_t k = 0; k < targets.size(); ++k)
            model.hits[k][j] = (plus->miss[k] - minus->miss[k]) * (0.5 / h);
        model.length[j] = (plus->length - minus->length) / (2.0 * h);
        for (size_t k = 0; k < goals.size(); ++k)
            model.slopes[k][j] = (plus->metrics[k] - minus->metrics[k]) / (2.0 * h);
    });
    if (stopping() || invalid_probe.load(std::memory_order_relaxed)) return {};
    // Descend the sensor misses first. Each sampling grid gets equal weight
    // even when the cheaper reverse model has a larger discretization error.
    std::vector<double> aim(dimensions);
    const size_t visits = params_.active_checkpoints.size();
    for (size_t first = 0; first < targets.size(); first += visits) {
        double peak = 0.0;
        for (size_t k = first; k < first + visits; ++k) peak = std::max(peak, start->miss[k].norm());
        if (peak <= 1e-7) continue;
        for (size_t k = first; k < first + visits; ++k) {
            const double weight = start->miss[k].norm2() / (peak * peak * peak);
            for (size_t j = 0; j < dimensions; ++j)
                aim[j] += weight * start->miss[k].dot(model.hits[k][j]);
        }
    }
    model.pin_exact_visits(targets);
    auto common = model.common_gradient(*start, targets);
    // Keep the original search order even when jobs complete out of order.
    // Later jobs stop as soon as an earlier direction has passed validation.
    std::vector<std::vector<double>> directions;
    for (const auto* objective : {&common, &aim, &model.length}) {
        if (objective->empty()) continue;
        for (size_t blocks : {1u, 2u}) {
            for (size_t b = 0; b < blocks; ++b) {
                std::vector<double> direction(dimensions);
                const size_t first = 2 * (knots * b / blocks);
                const size_t last = 2 * (knots * (b + 1) / blocks);
                std::copy(objective->begin() + first, objective->begin() + last, direction.begin() + first);
                directions.push_back(std::move(direction));
            }
        }
    }
    const size_t trials = 10 * directions.size();
    const size_t batch = workers ? workers->count() : 1;
    for (size_t first = 0; first < trials && !stopping(); first += batch) {
        const size_t count = std::min(batch, trials - first);
        std::vector<std::vector<Vec2>> proposals(count);
        std::atomic<size_t> winner{count};
        run_jobs(count, [&](size_t i) {
            const auto superseded = [&] { return stopping() || i > winner.load(std::memory_order_relaxed); };
            if (superseded()) return;
            const size_t index = first + i;
            const double radius = std::ldexp(spacing, -1 - static_cast<int>(index / directions.size()));
            auto step = directions[index % directions.size()];
            const double largest = largest_displacement(step);
            if (!(largest > 1e-10) || !std::isfinite(largest)) return;
            for (double& x : step) x *= -radius / largest;
            model.project(step, *start, targets, goals);
            for (int attempt = 0; attempt < 6 && !superseded() && largest_displacement(step) <= spacing; ++attempt) {
                auto proposal = move_controls(current, step);
                VisitRank rank;
                if (evaluate_move(proposal, rank) && rank <= best_alternative) {
                    proposals[i] = std::move(proposal);
                    size_t earlier = winner.load(std::memory_order_relaxed);
                    while (i < earlier && !winner.compare_exchange_weak(earlier, i, std::memory_order_relaxed)) {}
                    return;
                }
                if (superseded()) return;
                const auto actual = sample(proposal);
                if (!actual) break;
                std::vector<double> correction(dimensions);
                model.project(correction, *actual, targets, goals);
                if (dot(correction, correction) < 1e-16) break;
                for (size_t j = 0; j < dimensions; ++j) step[j] += correction[j];
            }
        });
        const size_t i = winner.load(std::memory_order_relaxed);
        if (stopping()) return {};
        if (i < count && accept(proposals[i], best_alternative)) return std::move(proposals[i]);
    }
    return {};
}

} // namespace cam
