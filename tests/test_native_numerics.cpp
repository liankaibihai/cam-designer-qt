#include "core/ai_optimizer.h"
#include "core/curve.h"
#include "core/forward_scoring.h"
#include "core/geometry_checks.h"
#include "core/kinematics_cam.h"
#include "core/project_io.h"
#include "core/reverse_export.h"
#include "core/route_editing.h"
#include "core/route_refinement.h"
#include "core/training_thread_tuner.h"

#include <QCryptographicHash>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char* label) {
    if (!ok) throw std::runtime_error(label);
}
void near(double value, double expected, double tolerance, const char* label) {
    check(std::isfinite(value) && std::abs(value - expected) <= tolerance, label);
}

void check_sample_profiles(const std::string& directory, const char* file, size_t point_count,
                           const char* theory_hash, const char* actual_hash) {
    const auto sample = cam::import_project_from_cam_or_mat(directory + "/" + file);
    check(sample.ok && sample.forward, "sample forward solution missing");
    auto verify = [&](const std::vector<cam::Vec2>& curve, const char* expected_hash) {
        check(curve.size() == point_count && curve.front() == curve.back(), "cam point count or closure");
        QByteArray rows;
        for (const auto& pt : curve) {
            check(pt.is_finite(), "nonfinite coordinate in sample profile");
            rows += QByteArray::number(std::llround(100 * pt.x)) + ',' +
                    QByteArray::number(std::llround(100 * pt.y)) + '\n';
        }
        check(QCryptographicHash::hash(rows, QCryptographicHash::Sha256).toHex() == expected_hash,
              "ordered cam coordinates differ from assembly reference at 0.01 mm");
    };
    verify(sample.forward->theo_cam, theory_hash);
    verify(sample.forward->actual_cam, actual_hash);
}

void known_cam_geometry() {
    constexpr double pitch_radius = 40;
    constexpr double roller_radius = 2;
    std::vector<cam::Vec2> pitch;
    for (int i = 0; i < 128; ++i) {
        const double t = 2 * cam::kPi * i / 128;
        pitch.emplace_back(pitch_radius * std::cos(t), pitch_radius * std::sin(t));
    }
    pitch.push_back(pitch.front());
    cam::RouteParams p;
    p.r = roller_radius;
    p.d = 2 * pitch_radius;
    for (int type = 1; type <= 5; ++type) {
        p.car_type = type;
        const auto profile = cam::compute_actual_cam_profile(pitch, p);
        check(profile.size() == pitch.size(), "constant lift circle lost samples");
        for (size_t i = 0; i < profile.size(); ++i) {
            const auto expected = pitch[i] * ((pitch_radius - roller_radius) / pitch_radius);
            near((profile[i] - expected).norm(), 0.0, 1e-11, "roller-offset concentric circle");
        }
    }
    p.r = 1.61;
    const auto radial = cam::compute_actual_cam_profile({{1,0},{2,0},{3,0},{1,2},{1,0}}, p);
    near((radial.at(1) - cam::Vec2{2,1.61}).norm(), 0.0, 1e-13, "radial slanted-roller limit");

    const auto initial = cam::compute_actual_cam_profile(pitch, p);
    pitch[pitch.size() - 2].x += 0.25;
    const auto reused = cam::compute_actual_cam_profile(pitch, p);
    auto other_roller = p;
    other_roller.r += 0.25;
    const auto wider = cam::compute_actual_cam_profile(pitch, other_roller);
    check(reused != wider && reused.front() != initial.front() &&
          reused == cam::compute_actual_cam_profile(pitch, p), "roller reuse invalidated the seam or dimensions");

    const auto repeated = cam::finalize_imported_project(cam::parse_cam_text(
        "segments_num=3\nbezier_index=2\ncontrol,0,0\ncontrol,0,0\ncontrol,0,0\n"));
    check(repeated.ok && !repeated.forward && !repeated.warnings.empty(), "invalid route must remain editable");
    const auto [exported, segments] = cam::prepare_export_contour(repeated.proj.control_points,
        cam::build_route_params(repeated.proj), 10);
    check(!exported.geometry_error.empty() && exported.actual_cam.empty(), "invalid cam must not export");
}

void imported_geometry_and_ratio() {
    const auto sparse = cam::finalize_imported_project(cam::parse_cam_text(
        "schema=cam-project/v0\ncontrol,0,0\ncontrol,100,0\ncontrol,200,0\n"));
    check(sparse.ok && sparse.forward.has_value(), "missing CAM fields must allow a straight route");
    const auto& p = sparse.proj;
    check(p.dh == 150 && p.i_total == 37.4 && p.d == 150 && p.c == 20 && p.r == 1 && p.f == 5,
          "native vehicle defaults");
    check(p.driving_x == -18.85 && p.driving_y == -120 && p.driven_x == 140 && p.driven_y == -120 &&
          p.sensor_x == 80 && p.sensor_y == 0, "native wheel and sensor offsets");
    check(sparse.forward->cum_driving_arc_mm.back() == 200 &&
          sparse.forward->i_needed == 0x1.b2995e7b7b603p-2, "native two-division rounding");

    auto boundary = cam::parse_cam_text("dh=200000\ni_total=1000000\nd=0.000001\n");
    cam::validate_project(boundary);
    check(boundary.dh == 200000 && boundary.i_total == 1e6 && boundary.d == 1e-6, "valid input range");
    boundary.dh = 0;
    boundary.i_total = 1e6 + 1;
    boundary.d = std::numeric_limits<double>::quiet_NaN();
    cam::validate_project(boundary);
    check(boundary.dh == 150 && boundary.i_total == 37.4 && boundary.d == 150, "out-of-range defaults");

    auto project = p;
    project.dh = 1;
    const double needed = 200.0 / cam::kPi;
    const double within_tolerance = needed - 1e-8;
    project.i_total = within_tolerance;
    check(cam::evaluate_project_forward(project).i_total_used == within_tolerance &&
          project.i_total == within_tolerance, "desktop relative ratio tolerance");
    const double raised = std::floor(needed * 1.03) + 1;
    check(cam::evaluate_forward_with_retry(project.control_points, cam::build_route_params(project)).i_total_used == raised,
          "AI candidate uses its own absolute tolerance");
    project.i_total = needed - 1e-6;
    check(cam::evaluate_project_forward(project).i_total_used == raised && project.i_total == raised,
          "over-capacity desktop route must update project and recalculate");
}

void return_curve_sample_count() {
    const auto long_route = cam::close_cam_push_curve({0, 1e9, 2e9}, {0, 1, 0}, 20000, 100000, 3);
    check(long_route.first.size() == 8 && long_route.second.size() == 8, "finite long return uses seven steps");
    const auto overflow = cam::close_cam_push_curve({0, 0.5, 1}, {0, 1, 0}, 1e6, 1e6, 3);
    check(overflow.first.size() == 2, "32-bit return step overflow uses a single step");
}

void curves_and_intersections() {
    auto straight = cam::generate_route_curve({{0,0},{10,0},{20,0}}, 3, 2, {1,0});
    check(straight.size() == 7, "missing terminal Bezier window");
    for (size_t i = 0; i < straight.size(); ++i)
        near((straight[i] - cam::Vec2{i * 10.0 / 3, 0}).norm(), 0.0, 1e-12, "straight window coordinate");
    std::vector<cam::Vec2> controls{{0,0},{9,1},{20,-3},{32,5},{40,8},{49,2},{60,0},{68,1}};
    cam::generate_route_curve(controls, 5, 3, {1,0});
    controls[3].y += 0.125;
    const auto updated = cam::generate_route_curve(controls, 5, 3, {1,0});
    cam::generate_route_curve(controls, 6, 3, {1,0});
    check(updated == cam::generate_route_curve(controls, 5, 3, {1,0}),
          "updated window overwrote a neighbor's shared endpoint");
    auto tiny = cam::resample_control_points({{0,0},{5e-11,0},{1e-10,0}},3,{1,0});
    near(tiny.at(1).x,2.5e-11,1e-24,"clamped near-zero segment direction");
    near(tiny.back().x,1e-10,1e-24,"resampling retains the final endpoint");
    auto bend = cam::resample_control_points({{0,0},{10,0},{10,10}}, 10, {1,0});
    near(bend.at(8).x, 11.571811, 1e-6, "resampling final incoming handle x");
    near(bend.at(8).y, 8.093124, 1e-6, "resampling final incoming handle y");
    auto hits = cam::count_crossings_full({{10,10},{11,10},{12,10000},
                                           {10.5,10.0000002},{10.5,11},{10,10}});
    check(hits.first == 2 && hits.second == std::vector<int>({1,0,0,0,0,0}), "scaled crossing tolerance or flags");
    near(1.0/cam::circumradius({0,0},{1e-5,0},{1e-5,1e-8}), 199999.9, 1e-5, "tiny nondegenerate triangle");
    check(std::isinf(cam::circumradius({0,0},{1,0},{2,0})), "collinear radius sentinel");
    const std::vector<cam::Vec2> closed{{0,0},{1,0},{2,0},{2,1},{0,1},{0,0}};
    std::vector<double> curvature;
    for (size_t i = 0; i + 1 < closed.size(); ++i) {
        const auto& next = i + 2 < closed.size() ? closed[i + 2] : closed[1];
        curvature.push_back(1.0 / cam::circumradius(closed[i], closed[i + 1], next));
    }
    check(cam::closed_profile_curvature_energy(closed) == cam::norm_energy(curvature),
          "closed curvature must include the seam and treat collinear edges as zero curvature");
}

void checkpoint_modes() {
    cam::RouteParams sparse;
    sparse.active_checkpoints = {{-1,0},{5,3},{20,4}};
    const auto missed = cam::match_checkpoints({{0,0},{10,0}}, sparse);
    check(missed.dists.size() == 3, "missing checkpoint distances");
    near(missed.dists[0], 1.0, 1e-12, "starting sensor offset must count");
    near(missed.dists[1], 3.0, 1e-12, "unvisited intermediate checkpoint counted as a hit");
    near(missed.dists[2], std::hypot(10.0,4.0), 1e-12, "finish is anchored at the end of the route");
    sparse.cp_match_mode = 2;
    sparse.active_checkpoints = {{0,0},{24,0},{6,0},{30,0}};
    const auto reversed = cam::match_checkpoints({{0,0},{10,0},{20,0},{30,0}}, sparse);
    check(reversed.arc_positions[1] < reversed.arc_positions[2] && reversed.dists[1] + reversed.dists[2] > 0,
          "individually nearest visits in reverse order cannot both count as hits");
    const std::vector<cam::Vec2> path{{0,0},{1,0},{2,0},{3,0},{3,1},{2,1},{1,1},{0,1}};
    cam::RouteParams params;
    params.active_checkpoints = {{0,0},{1.7,1},{0,1}};
    check(params.cp_match_mode == 0, "wrong default checkpoint mode");
    auto fast = cam::match_checkpoints(path,params);
    check(fast.matched_indices[1] == 2, "legacy scan skipped first local minimum");
    near(fast.dists[1], 1, 1e-14, "legacy distance to the incoming edge");
    near(fast.dists_sq[1], 1.09, 1e-14, "projection uses outgoing edge");
    for (int mode : {1,2,3}) {
        params.cp_match_mode = mode;
        auto match = cam::match_checkpoints(path,params);
        check(match.matched_indices[1] == 5, "monotone matcher missed return path");
        near(match.dists[1],0,1e-12,"return path distance");
    }
    params.cp_point_to_line_mode = true;
    check(cam::match_checkpoints(path,params).matched_indices == fast.matched_indices, "mode 3 line fallback");
    params.cp_point_to_line_mode = false;
    for (int mode : {5,6}) {
        params.cp_match_mode = mode;
        params.cp_match_cache = std::make_shared<cam::CheckpointMatchCache>();
        params.cp_match_cache->scan_lookahead = 4;
        check(cam::match_checkpoints(path,params).dists == fast.dists, "uncached fallback");
        check(cam::match_checkpoints(path,params).matched_indices[1] == 5, "cached validation and DP dispatch");
        auto moved = path;
        moved.front().y += 0.01;
        params.cp_match_cache->read_only = true;
        check(cam::match_checkpoints(moved,params).matched_indices[1] == 2, "stale cache must fall back");
        check(params.cp_match_cache->sensor_path == path, "read-only cache was overwritten");
    }
    params.cp_match_mode = 4;
    params.active_checkpoints = {{0,0},{0,2},{3,2},{1,2},{2,0}};
    auto repaired = cam::match_checkpoints({{0,0},{0,2},{2,1},{2,1},{2,1},{1,1},{3,1},{1,3},{2,0}},params);
    check(repaired.matched_indices[3] == 7, "mode 4 monotonic repair");
    near(repaired.dists[3],std::sqrt(0.1),1e-12,"repaired distance");
}

void project_checkpoints_on_overlapping_legs() {
    cam::CamProject project;
    project.sensor_x = 0.0;
    project.control_points_num = 50;
    project.bezier_index = 3;
    auto add_checkpoint = [&](double x, double y) {
        cam::Checkpoint cp;
        cp.x = x;
        cp.y = y;
        cp.order = static_cast<int>(project.checkpoints.size()) + 1;
        project.checkpoints.push_back(cp);
    };
    for (int i = 0; i < 14; ++i) add_checkpoint(i * 100.0, 0.0);
    for (int i = 13; i >= 5; --i) add_checkpoint(i * 100.0, 40.0);

    std::vector<cam::Vec2> track;
    for (size_t i = 0; i < 21; ++i) {
        const auto& cp = project.checkpoints[i];
        track.emplace_back(cp.x, cp.y);
        if (i == 13) {
            track.emplace_back(1400, 0);
            track.emplace_back(1400, 40);
        }
    }
    auto detour = track;
    detour.insert(detour.end(), {{700,0}, {600,0}, {500,0}, {500,40}, {600,40}, {500,40}});
    auto params = cam::build_route_params(project);
    const auto ordered = cam::match_checkpoints(detour, params);
    params.cp_match_mode = 0;
    const auto legacy = cam::match_checkpoints(detour, params);
    near(legacy.dists[21], 40.0, 1e-10, "fixture must reproduce early match on the wrong leg");
    near(ordered.dists[7], 0.0, 1e-10, "checkpoint 8 moved off its outbound leg");
    near(ordered.dists[21], 0.0, 1e-10, "checkpoint 22 must match its own return leg");
    check(ordered.arc_positions[21] > legacy.arc_positions[21] && ordered.arc_positions[21] > ordered.arc_positions[20],
          "checkpoint 22 matched before the correct leg");

    track.insert(track.end(), {{600,40}, {500,40}});
    project.control_points = track;
    const auto old = project.checkpoints;
    project.checkpoints[21].x = old[7].x;
    project.checkpoints[21].y = old[7].y;
    check(cam::smart_commit_checkpoints(old, project, track) == cam::CheckpointCommitAction::RebuildRoute,
          "the visit to checkpoint 8 cannot satisfy moved checkpoint 22");
    project.checkpoints[21] = old[21];
    project.checkpoints[21].y += 2.0;
    check(cam::smart_commit_checkpoints(old, project, track) == cam::CheckpointCommitAction::RecalcForwardOnly,
          "small correction on the correct leg needlessly rebuilt the route");

    project.checkpoints = old;
    const auto initialized = cam::create_control_points_from_checkpoints(project);
    check(initialized.ok, "cannot fit a route from ordered outbound and return checkpoints");
    const auto forward = cam::evaluate_forward_with_retry(project.control_points, cam::build_route_params(project));
    check(initialized.pass2_cp_dists == forward.cp_dists && forward.cp_arc_positions[20] < forward.cp_arc_positions[21],
          "route fitting and forward scoring disagree about checkpoint 22");
}

void straight_route_training() {
    cam::RouteParams p;
    p.segments_num = 5;
    p.bezier_index = 4;
    p.i_total = 1.08;
    p.sensor_offset = {0,0};
    p.driving_offset = {0,-20};
    p.active_checkpoints = {{0,0},{60,0},{240,0},{300,0}};
    p.active_weights.assign(4, 10);
    std::vector<cam::Vec2> controls{{0,0},{50,0},{100,0},{140,38},{180,-30},{215,0},{260,0},{300,0}};
    cam::AiOptions opts;
    opts.prefer_short_route = true;
    opts.train_times = 100;
    opts.worker_threads = 1;
    cam::RouteParams check_params = p;
    check_params.segments_num = 50;
    check_params.extrap_order = cam::extrapolation_order(50, p.bezier_index);
    check_params.cp_match_mode = 2;
    const auto seed = cam::evaluate_candidate_with_retry(controls, check_params, p.i_total);
    check(seed.cum_driving_arc_mm.back() > 300.1, "test needs a detour");
    double last_length = seed.cum_driving_arc_mm.back();
    int published = 0;
    auto verified = controls;
    const auto solution = cam::optimize_route(controls, {}, p, opts, [&](const auto& progress) {
        check(progress.segments_num == check_params.segments_num, "preview uses a different grid from acceptance");
        const auto geometry = cam::evaluate_candidate_with_retry(progress.current_control, check_params, p.i_total);
        const double length = geometry.cum_driving_arc_mm.back();
        check(length <= last_length + 1e-8, "training lengthened a feasible straight course");
        check(geometry.cp_dists.size() == seed.cp_dists.size(), "training skipped a target");
        for (size_t j = 0; j < seed.cp_dists.size(); ++j)
            check(geometry.cp_dists[j] <= seed.cp_dists[j] + 1.01e-7, "training lost an individual target");
        verified = progress.current_control;
        last_length = length;
        ++published;
    });
    check(published == opts.train_times && verified == solution.final_control, "unvalidated route returned to the caller");
    near(last_length, 300.0, 1e-7, "collinear targets should admit the straight-line distance");
    const auto straight = cam::evaluate_candidate_with_retry(verified, check_params, p.i_total);
    near(straight.max_cp_dist, 0.0, 1e-7, "straight route must still visit every target");

    cam::OptimizeStopRequests stop;
    stop.at_local_optimum.store(true);
    opts.train_times = 1000;
    const auto plateau = cam::optimize_route(verified, {}, p, opts, nullptr, nullptr, &stop);
    check(plateau.stop_reason == cam::OptimizeStopReason::AtLocalOptimum &&
          plateau.final_control == verified && plateau.last_route_change == 0 &&
          plateau.score_history.size() > verified.size() && plateau.score_history.size() <= 1000,
          "local stop must try the available joint moves before returning the original straight route");

    cam::OptimizeStopRequests user_stop;
    int interrupted_round = 0;
    opts.worker_threads = 2;
    const auto interrupted = cam::optimize_route(verified, {}, p, opts, nullptr, nullptr, &user_stop, {}, [&](int round) {
        interrupted_round = round;
        user_stop.after_round.store(true);
    });
    check(interrupted_round > 0 && interrupted.stop_reason == cam::OptimizeStopReason::AfterRound &&
          interrupted.score_history.size() == static_cast<size_t>(interrupted_round) &&
          interrupted.final_control == verified, "stopping joint search published an unfinished round");

    p.active_checkpoints = {{0,0},{150,40},{300,0}};
    p.active_weights.assign(3, 10);
    opts.train_times = 15;
    check_params.active_checkpoints = p.active_checkpoints;
    check_params.active_weights = p.active_weights;
    const auto conflict = cam::optimize_route(verified, {}, p, opts);
    check(conflict.final_control == verified && conflict.last_route_change == 0,
          "reaching an off-axis point from a straight path must not silently add steering or travel");
    p.i_total = 0.1;
    const auto undersized = cam::optimize_route(verified, {}, p, opts);
    check(undersized.stop_reason == cam::OptimizeStopReason::NoFiniteCandidate &&
          undersized.final_control == verified && undersized.best_i_total == p.i_total,
          "training silently changed the project's transmission ratio");
}

void shorten_route_through_fixed_visits() {
    const std::vector<cam::Vec2> controls{{0,0},{40,0},{80,8},{110,40},{140,75},{170,85},{210,55},
                                          {245,10},{280,-10},{315,-28},{350,-12},{385,0},{430,0}};
    cam::RouteParams p;
    p.segments_num = 50;
    p.bezier_index = 3;
    p.extrap_order = cam::extrapolation_order(p.segments_num, p.bezier_index);
    p.cp_match_mode = 2;
    p.driving_offset = {-8,-32};
    p.sensor_offset = {12,0};
    p.i_total = 1.8;
    const auto seed = cam::evaluate_candidate_with_retry(controls, p, p.i_total);
    // Pin six exact sensor visits on an S-bend. The single-control search
    // left this entire control polygon unchanged.
    for (double fraction : {0.0, 0.2, 0.43, 0.71, 0.88, 1.0}) {
        const auto i = static_cast<size_t>(std::lround(fraction * (seed.sensor_path.size() - 1)));
        p.active_checkpoints.push_back(seed.sensor_path.at(i));
    }
    cam::AiOptions opts;
    opts.prefer_short_route = true;
    opts.train_times = 132;
    opts.worker_threads = 1;
    const auto fixed = cam::optimize_route(controls, {}, p, opts);
    const auto exact = cam::evaluate_forward_with_retry(fixed.final_control, p, p.i_total);
    check(exact.max_cp_dist <= 1.01e-7, "training displaced an exact pin");

    // Give the four interior visits a measured initial offset, as in a saved project.
    for (size_t k = 1; k + 1 < p.active_checkpoints.size(); ++k) p.active_checkpoints[k].y += 0.65;
    const auto measured_seed = cam::evaluate_forward_with_retry(controls, p, p.i_total);
    auto fine_params = p;
    fine_params.segments_num *= 2;
    fine_params.extrap_order = cam::extrapolation_order(fine_params.segments_num, p.bezier_index);
    const auto fine_seed = cam::evaluate_forward_with_retry(controls, fine_params, p.i_total);
    auto previous_coarse = measured_seed, previous_fine = fine_seed;
    auto previous_tracking = cam::dense_route_tracking(controls, p, measured_seed).value();
    auto verify = [&](const auto& current, const auto& previous_geometry) {
        const auto current_peaks = std::minmax_element(current.steer_rad.begin(), current.steer_rad.end());
        const auto previous_peaks = std::minmax_element(previous_geometry.steer_rad.begin(), previous_geometry.steer_rad.end());
        check(*current_peaks.first + 1e-12 >= *previous_peaks.first && *current_peaks.second <= *previous_peaks.second + 1e-12,
              "directional steering peak grew");
        for (size_t k = 0; k < current.terms.size(); ++k)
            check(current.terms[k] <= previous_geometry.terms[k] + 1e-12 * std::max(1.0, previous_geometry.terms[k]),
                  "shorter geometry traded away a native penalty");
        for (size_t k = 0; k < current.cp_dists.size(); ++k)
            check(current.cp_dists[k] <= previous_geometry.cp_dists[k] + 1.01e-7, "individual visit regressed");
        check(current.max_pressure_angle_deg <= previous_geometry.max_pressure_angle_deg + 1e-10 &&
              current.i_total_used == previous_geometry.i_total_used, "mechanical limits changed");
    };
    auto previous = controls;
    int last_change = 0;
    const auto solution = cam::optimize_route(controls, {}, p, opts, [&](const auto& progress) {
        if (previous != progress.current_control) {
            const auto current = cam::evaluate_forward_with_retry(progress.current_control, p, p.i_total);
            const auto fine = cam::evaluate_forward_with_retry(progress.current_control, fine_params, p.i_total);
            verify(current, previous_coarse);
            verify(fine, previous_fine);
            const auto tracking = cam::dense_route_tracking(progress.current_control, p, current).value();
            check(tracking.closure_mm.first <= previous_tracking.closure_mm.first + 1.01e-7 && tracking.closure_mm.second <= previous_tracking.closure_mm.second + 1.01e-7,
                  "shortening increased the dense reverse tracking error");
            for (size_t k = 0; k < tracking.visits.size(); ++k)
                check(tracking.visits[k] <= previous_tracking.visits[k] + 1.01e-7, "replayed cam missed a protected visit");
            previous_coarse = current;
            previous_fine = fine;
            previous_tracking = tracking;
            previous = progress.current_control;
            last_change = progress.round;
        }
        check(progress.last_route_change == last_change, "reported progress on an unchanged route");
    });
    const auto final = cam::evaluate_candidate_with_retry(solution.final_control, p, p.i_total);
    check(final.max_cp_dist < measured_seed.max_cp_dist && solution.last_route_change == last_change,
          "joint search failed to improve an ordered sensor visit");
}

void longer_route_can_correct_a_visit() {
    cam::RouteParams p;
    p.segments_num = 50;
    p.bezier_index = 5;
    p.extrap_order = cam::extrapolation_order(50, 5);
    p.cp_match_mode = 2;
    p.sensor_offset = {0, 0};
    p.driving_offset = {0, -27};
    p.i_total = 1.86;
    // The seed stops early. A shallow arc reaches the endpoint and middle target.
    const std::array start_x{0.0, 38.75, 74.5, 124.5, 166.0, 198.125, 213.5, 259.375, 308.0};
    const std::array y_error{0, -1, 3, 6, 6, 2, 4, 6, 0};
    std::vector<cam::Vec2> start, corrected;
    for (size_t k = 0; k < start_x.size(); ++k) {
        const double t = static_cast<double>(k) / (start_x.size() - 1);
        const double y = 20.0 * std::pow(std::sin(cam::kPi * t), 2);
        start.emplace_back(start_x[k], y + y_error[k]);
        corrected.emplace_back(312.0 * t, y);
    }
    const auto course = cam::evaluate_forward_with_retry(corrected, p);
    for (double fraction : {0.0, 0.5, 1.0})
        p.active_checkpoints.push_back(course.sensor_path.at(std::lround(fraction * (course.sensor_path.size() - 1))));
    p.active_weights.assign(3, 10);
    const auto seed = cam::evaluate_forward_with_retry(start, p);
    cam::RouteRefinement search(p, start);
    cam::VisitRank rank;
    const auto candidate = search.evaluate_move(corrected, rank);
    check(candidate && candidate->cum_driving_arc_mm.back() > seed.cum_driving_arc_mm.back() + 2.0 &&
          seed.max_cp_dist > 4.0 && candidate->max_cp_dist < 1e-7, "rejected a longer route correcting the visits");
    check(search.choose(start, corrected, 1, false, rank) == corrected, "a verified detour was discarded");
}

void training_thread_selection() {
    for (int optimum : {1, 6, 17, 26, 28}) {
        cam::TrainingThreadTuner tuner(28, 1000);
        std::array<int, 29> visits{};
        for (int round = 0; round < 1000; ++round) {
            tuner.begin_round(round + 1);
            const int workers = tuner.workers();
            check(workers >= 1 && workers <= 28, "automatic worker count out of bounds");
            const int density = 3 + round / 5;
            const double jitter = ++visits[workers] % 3 == 0 ? 200.0 : 0.0;
            tuner.record(density * (1.0 + std::abs(workers - optimum) + jitter), density);
        }
        check(!tuner.measuring() && tuner.workers() == optimum, "tuner missed measured optimum");
    }
    cam::TrainingThreadTuner changing(28, 1000);
    for (int round = 1; round <= 1000; ++round) {
        changing.begin_round(round);
        const int optimum = round < 150 ? 18 : 28;
        changing.record(1.0 + std::abs(changing.workers() - optimum), 1);
        if (round == 100) check(changing.workers() == 18, "initial tuning missed light workload");
    }
    check(changing.workers() == 28, "later workload did not correct an early downshift");
    cam::TrainingThreadTuner short_run(7, 4);
    cam::TrainingThreadTuner serial(1, 1000);
    check(!short_run.measuring() && short_run.workers() == 7, "short run paid calibration cost");
    check(!serial.measuring() && serial.workers() == 1, "single worker should stay fixed");
}

void profile_scores() {
    const std::vector<cam::Vec2> controls{{0,0},{100,0},{150,100},{240,160},{300,60},{400,0}};
    cam::RouteParams params;
    params.car_type = 5;
    params.segments_num = 4;
    params.bezier_index = 3;
    params.active_checkpoints = {controls.front(),controls[3],controls.back()};
    params.active_weights = {10,10,10};
    auto result = cam::evaluate_forward(controls,params);
    const auto retry_display = cam::evaluate_forward_with_retry(controls, params, 0.1);
    const auto retry_candidate = cam::evaluate_candidate_with_retry(controls, params, 0.1);
    check(retry_display.i_total_used > 0.1 && retry_display.i_total_used == retry_candidate.i_total_used &&
          retry_display.terms == retry_candidate.terms && retry_display.cp_dists == retry_candidate.cp_dists &&
          retry_display.steer_rad == retry_candidate.steer_rad &&
          retry_display.driving_wheel == retry_candidate.driving_wheel &&
          retry_display.sensor_path == retry_candidate.sensor_path &&
          retry_display.theo_cam == retry_candidate.theo_cam && retry_display.actual_cam == retry_candidate.actual_cam,
          "candidate forward changed the score or geometry during ratio retry");
    check(!retry_display.rear_center.empty() && !retry_display.driven_wheel.empty() &&
          retry_candidate.rear_center.empty() && retry_candidate.driven_wheel.empty(),
          "only full forward results need the rear center and driven-wheel tracks");
    auto sparse = params;
    sparse.active_weights = {7};
    check(cam::evaluate_forward(controls, sparse).active_weights == std::vector<int>({7,10,10}),
          "missing checkpoint weights must default to ten");

    auto cached_params = sparse;
    cached_params.cp_match_mode = 6;
    cam::AiOptions one_round;
    one_round.train_times = 1;
    one_round.worker_threads = 1;
    const auto automatic = cam::optimize_route(controls, {}, cached_params, one_round);
    cached_params.cp_match_cache = std::make_shared<cam::CheckpointMatchCache>();
    auto& cache = *cached_params.cp_match_cache;
    cache.sensor_path = result.sensor_path;
    cache.matches = cam::match_checkpoints(result.sensor_path, sparse);
    cache.read_only = true;
    const auto seeded = cam::optimize_route(controls, {}, cached_params, one_round);
    check(automatic.score_history.size() == 2 && automatic.score_history == seeded.score_history &&
          automatic.final_control == seeded.final_control, "mode 6 automatic baseline differs from a seeded run");

    auto compare_threads = [&](bool read_only) {
        auto replay = [&](int threads) {
            auto match_params = cached_params;
            if (!read_only) match_params.cp_match_cache = std::make_shared<cam::CheckpointMatchCache>();
            auto options = one_round;
            options.train_times = 8;
            options.worker_threads = threads;
            options.guard_enable = true;
            return cam::optimize_route(controls, {}, match_params, options, [&](const auto& frame) {
                check(!frame.measuring_threads && frame.worker_threads == (read_only ? threads : 1),
                      "fixed threads or writable-cache serialization ignored");
            });
        };
        const auto serial = replay(1);
        const auto parallel = replay(4);
        check(serial.score_history.size() == 9 && serial.score_history == parallel.score_history &&
              serial.final_control == parallel.final_control && serial.final_gradient == parallel.final_gradient,
              "worker count changed the guarded training trajectory");
    };
    compare_threads(true);
    compare_threads(false);

    auto geometry_only = params;
    geometry_only.compute_full_metrics = false;
    auto preview = cam::evaluate_forward(controls,geometry_only);
    check(preview.actual_cam == result.actual_cam && preview.cp_dists.empty() &&
          preview.terms == std::array<double,12>{}, "optional full-scoring gate");
    const auto& actual = result.actual_cam;
    check(actual.size() > 3 && actual.front() == actual.back(), "slanted cam closure");
    const size_t n = actual.size();
    double longest = 0, turn_energy = 0, pressure_energy = 0, peak_pressure = 0;
    std::vector<cam::Vec2> tangents(n);
    for (size_t i = 0; i < n; ++i) {
        if (i > 0) longest = std::max(longest,(actual[i]-actual[i-1]).norm());
        auto v = actual[(i+1)%n] - actual[(i+n-1)%n];
        tangents[i] = v * (1.0/v.norm());
        double q = actual[i].dot(result.theo_cam[i]-actual[i]) / (params.r*actual[i].norm());
        double angle = std::acos(std::clamp(q,-1.0,1.0));
        pressure_energy += angle*angle;
        peak_pressure = std::max(peak_pressure, angle);
    }
    for (size_t i = 1; i < n; ++i) {
        double angle = std::acos(std::clamp(tangents[i].dot(tangents[i-1]),-1.0,1.0));
        turn_energy += angle*angle;
    }
    near(result.terms[8], 2*cam::kPi*params.d/(std::sqrt(double(n))*longest), 1e-10, "default maximum chord");
    auto arc_energy_params = params;
    arc_energy_params.arclength_max_mode = false;
    const auto arc_energy = cam::evaluate_forward(controls, arc_energy_params);
    const double ideal = (params.d + params.d) * cam::kPi / static_cast<double>(n);
    double relative_length_sq = 0.0;
    for (size_t i = 1; i < n; ++i) {
        const double relative_length = ideal / std::max(1e-10, (actual[i] - actual[i - 1]).norm());
        relative_length_sq += relative_length * relative_length;
    }
    check(arc_energy.actual_cam == actual &&
          arc_energy.terms[8] == std::sqrt(relative_length_sq / static_cast<double>(n)) * static_cast<double>(n),
          "alternate arc-length score changed");
    near(result.terms[10], std::sqrt(turn_energy*(n-1)), 1e-8, "tangent score at closure");
    near(result.terms[11], std::sqrt(pressure_energy*n), 1e-8, "pressure score at closure");
    near(result.max_pressure_angle_deg, peak_pressure * 180.0 / cam::kPi, 1e-8, "peak pressure angle in degrees");
    cam::AiOptions options;
    options.train_times = 2;
    options.worker_threads = 1;
    options.study_rate = std::numeric_limits<double>::quiet_NaN();
    int published = 0;
    const auto failed = cam::optimize_route(controls, {}, params, options,
        [&](const auto&) { ++published; }, nullptr, nullptr,
        [&](int, const auto&, const auto&, double) { ++published; });
    check(failed.stop_reason == cam::OptimizeStopReason::NoFiniteCandidate && published == 0 &&
          failed.final_control == controls && failed.score_history.size() == 1, "nonfinite momentum escaped the round");

    auto guards = cam::compute_guard_summary(result);
    near(guards.steer_d1_rms, std::sqrt(result.terms[2]/(result.steer_rad.size()-1)),1e-12,"guard d1");
    near(guards.steer_d2_rms, std::sqrt(result.terms[3]/(result.steer_rad.size()-2)),1e-12,"guard d2");
}
}

int main(int argc, char** argv) {
    try {
        known_cam_geometry();
        if (argc == 2) {
            // Full p141 reference arrays, rounded to hundredths of a millimetre as in the SW export.
            check_sample_profiles(argv[1], "sample-race.cam", 1084,
                "3677b9c1fa6561dba841bef7dab1be3799d553d26ef7bbb5de552514eecf86cb",
                "44177e917055f80fada74394348963f555074d5e85be403349e99b0fa8603293");
            check_sample_profiles(argv[1], "sample-type5-round140.cam", 10995,
                "d0c3a1a9e60fd8820b61aa3eeef0a41a58c89ee329f49f61bb1b5c5fbea33502",
                "8760889bf57057279f2536c935f9112b6f1adc77ae2a2ac6261a184151804baf");
        }
        imported_geometry_and_ratio();
        return_curve_sample_count();
        curves_and_intersections();
        checkpoint_modes();
        project_checkpoints_on_overlapping_legs();
        straight_route_training();
        shorten_route_through_fixed_visits();
        longer_route_can_correct_a_visit();
        training_thread_selection();
        profile_scores();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
