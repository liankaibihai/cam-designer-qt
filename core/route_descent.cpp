#include "core/route_refinement.h"

#include "core/forward_scoring.h"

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
    double turn;     // accumulated change of heading, radians
    std::vector<double> pressure; // one maximum pressure angle per sampling grid, degrees
};

bool append_grid(Measurement& m, const ForwardResult& f, const std::vector<Vec2>& targets) {
    if (!f.geometry_error.empty() || f.cp_proj_points.size() != targets.size() ||
        !std::isfinite(f.max_pressure_angle_deg)) return false;
    for (size_t k = 0; k < targets.size(); ++k) {
        const auto miss = f.cp_proj_points[k] - targets[k];
        if (!miss.is_finite()) return false;
        m.miss.push_back(miss);
    }
    m.pressure.push_back(f.max_pressure_angle_deg);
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
    LocalModel(size_t checkpoints, size_t grids, size_t dimensions)
        : hits(checkpoints, std::vector<Vec2>(dimensions)),
          length(dimensions), turn(dimensions), pressure(grids, std::vector<double>(dimensions)) {}

    std::vector<std::vector<Vec2>> hits;
    std::vector<double> length, turn;
    std::vector<std::vector<double>> pressure;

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
                 double turn_limit, const std::vector<double>& pressure_limits) const {
        for (const auto& pin : pins) {
            const auto miss = at.miss[pin.visit];
            const double error = (pin.x_axis ? miss.x : miss.y) + dot(pin.row, step);
            for (size_t j = 0; j < step.size(); ++j) step[j] -= (error / pin.slope) * pin.unit[j];
        }
        std::vector<double> normal(step.size());
        for (int pass = 0; pass < 24; ++pass) {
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
            remove_excess(step, turn, at.turn + dot(turn, step) - turn_limit);
            for (size_t g = 0; g < pressure.size(); ++g)
                remove_excess(step, pressure[g], at.pressure[g] + dot(pressure[g], step) - pressure_limits[g]);
        }
    }
};

} // namespace

std::vector<Vec2> RouteRefinement::coupled_descent(const std::vector<Vec2>& current, double max_length,
                                                  size_t knots, const std::atomic<bool>* cancel) {
    const double spacing = accepted_.cum_driving_arc_mm.back() / static_cast<double>(current.size() - 1);
    if (!(spacing > 0.0) || !std::isfinite(spacing)) return {};
    const size_t dimensions = 2 * knots;
    std::vector<double> targets = limits_;
    // Reserve a little room for linearization error on the search grid.
    // The verification grid has its own measured limits.
    for (double& d : targets) d *= 0.98;
    std::vector<double> pressure_goals{pressure_limit_};
    if (verification_) {
        targets.insert(targets.end(), verification_->limits.begin(), verification_->limits.end());
        pressure_goals.push_back(verification_->pressure_limit);
    }
    LocalModel model(targets.size(), pressure_goals.size(), dimensions);
    auto sample = [&](const std::vector<Vec2>& points) -> std::optional<Measurement> {
        const auto f = evaluate_candidate_with_retry(points, params_, accepted_.i_total_used);
        if (f.cum_driving_arc_mm.empty()) return {};
        Measurement measured{{}, f.cum_driving_arc_mm.back(), route_total_turn(f.front_route), {}};
        if (!std::isfinite(measured.length) || !std::isfinite(measured.turn) ||
            !append_grid(measured, f, params_.active_checkpoints)) return {};
        if (verification_) {
            const auto fine = evaluate_candidate_with_retry(points, verification_->params, f.i_total_used);
            if (!append_grid(measured, fine, params_.active_checkpoints)) return {};
        }
        return measured;
    };
    const auto start = sample(current);
    if (!start) return {};
    // Central differences over a small fraction of the control spacing are
    // less sensitive to a change of roller contact than a one-sided probe.
    const double h = std::max(1e-6, spacing / 512.0);
    std::vector<double> probe(dimensions);
    for (size_t j = 0; j < dimensions; ++j) {
        if (cancel && cancel->load(std::memory_order_relaxed)) return {};
        probe[j] = h;
        const auto plus = sample(move_controls(current, probe));
        probe[j] = -h;
        const auto minus = sample(move_controls(current, probe));
        probe[j] = 0.0;
        if (!plus || !minus) return {};
        for (size_t k = 0; k < targets.size(); ++k)
            model.hits[k][j] = (plus->miss[k] - minus->miss[k]) * (0.5 / h);
        model.length[j] = (plus->length - minus->length) / (2.0 * h);
        model.turn[j] = (plus->turn - minus->turn) / (2.0 * h);
        for (size_t g = 0; g < pressure_goals.size(); ++g)
            model.pressure[g][j] = (plus->pressure[g] - minus->pressure[g]) / (2.0 * h);
    }
    model.pin_exact_visits(targets);
    constexpr double angle_margin_deg = 0.02;
    const double turn_goal = std::max(0.0, turning_ - angle_margin_deg * kPi / 180.0);
    for (double& p : pressure_goals) p = std::max(0.0, p - angle_margin_deg);
    auto try_direction = [&](std::vector<double> step, double radius) -> std::vector<Vec2> {
        const double largest = largest_displacement(step);
        if (!(largest > 1e-10) || !std::isfinite(largest)) return {};
        for (double& x : step) x *= -radius / largest;
        model.project(step, *start, targets, turn_goal, pressure_goals);
        for (int attempt = 0; attempt < 6 && largest_displacement(step) <= spacing; ++attempt) {
            if (cancel && cancel->load(std::memory_order_relaxed)) break;
            auto proposal = move_controls(current, step);
            if (accept(proposal, false, max_length)) return proposal;
            const auto actual = sample(proposal);
            if (!actual || actual->length >= start->length) break;
            std::vector<double> correction(dimensions);
            model.project(correction, *actual, targets, turn_goal, pressure_goals);
            if (dot(correction, correction) < 1e-16) break;
            for (size_t j = 0; j < dimensions; ++j) step[j] += correction[j];
        }
        return {};
    };
    // A pressure peak on one bend need not prevent an improvement elsewhere.
    // Try shortening the full route and its two halves before reducing scale.
    for (int level = 1; level <= 10; ++level) {
        if (cancel && cancel->load(std::memory_order_relaxed)) return {};
        const double radius = std::ldexp(spacing, -level);
        for (size_t blocks : {1u, 2u}) {
            for (size_t b = 0; b < blocks; ++b) {
                std::vector<double> direction(dimensions);
                const size_t first = 2 * (knots * b / blocks);
                const size_t last = 2 * (knots * (b + 1) / blocks);
                std::copy(model.length.begin() + first, model.length.begin() + last, direction.begin() + first);
                auto proposal = try_direction(std::move(direction), radius);
                if (!proposal.empty()) return proposal;
            }
        }
    }
    return {};
}

} // namespace cam
