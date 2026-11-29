#include "gui/track_canvas.h"

#include <QFontMetricsF>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <limits>

namespace cam::gui {

namespace {

double tickStep(double span, int target) {
    const double raw = span / std::max(2, target);
    if (!(raw > 0) || !std::isfinite(raw)) return 1.0;
    const double magnitude = std::pow(10.0, std::floor(std::log10(raw)));
    const double fraction = raw / magnitude;
    if (fraction <= 1) return magnitude;
    if (fraction <= 2) return 2 * magnitude;
    if (fraction <= 5) return 5 * magnitude;
    return 10 * magnitude;
}

} // namespace

TrackCanvasWidget::TrackCanvasWidget(QWidget* parent) : QWidget(parent) {
    setMouseTracking(true);
    setMinimumSize(360, 320);
    setFocusPolicy(Qt::ClickFocus);
    setObjectName(QStringLiteral("AreaPlot"));
    zoom_animation_.setStartValue(0.0);
    focus_animation_.setEasingCurve(QEasingCurve::InOutSine);
    connect(&focus_animation_, &QVariantAnimation::valueChanged, this, [this](const QVariant& bounds) {
        fitBounds(bounds.toRectF());
    });
    zoom_animation_.setEndValue(1.0);
    zoom_animation_.setDuration(300);
    zoom_animation_.setEasingCurve(QEasingCurve::InOutSine);
    connect(&zoom_animation_, &QVariantAnimation::valueChanged, this, [this](const QVariant& value) {
        const double t = value.toDouble();
        scale_ = std::lerp(zoom_start_scale_, zoom_target_scale_, t);
        view_center_ = zoom_start_center_ + (zoom_target_center_ - zoom_start_center_) * t;
        updatePlotGeometry();
        update();
    });
}

QRect TrackCanvasWidget::plotRect() const {
    return plot_rect_.toRect();
}

QRectF TrackCanvasWidget::availablePlotRect() const {
    QFont tick_font(QStringLiteral("Microsoft YaHei UI"));
    tick_font.setPointSizeF(10.0 * std::clamp(width() / 720.0, 0.75, 1.0));
    const double left = std::max(52.0, QFontMetricsF(tick_font).horizontalAdvance(QStringLiteral("-00000")) + 20.0);
    return {left, 30.0, std::max(1.0, width() - left - 24.0), std::max(1.0, height() - 76.0)};
}

void TrackCanvasWidget::clampViewCenter() {
    const QPointF center = field_bounds_.center();
    const double room_x = std::max(0.0, (field_bounds_.width() - available_rect_.width() / scale_) * 0.5);
    const double room_y = std::max(0.0, (field_bounds_.height() - available_rect_.height() / scale_) * 0.5);
    view_center_.x = std::clamp(view_center_.x, center.x() - room_x, center.x() + room_x);
    view_center_.y = std::clamp(view_center_.y, center.y() - room_y, center.y() + room_y);
}

void TrackCanvasWidget::updatePlotGeometry() {
    const QSizeF size(std::min(available_rect_.width(), field_bounds_.width() * scale_),
                      std::min(available_rect_.height(), field_bounds_.height() * scale_));
    plot_rect_ = QRectF(QPointF(), size);
    plot_rect_.moveCenter(available_rect_.center());
    clampViewCenter();
}

void TrackCanvasWidget::animateView(double scale, Vec2 center) {
    zoom_animation_.stop();
    zoom_start_scale_ = scale_;
    zoom_target_scale_ = scale;
    zoom_start_center_ = view_center_;
    zoom_target_center_ = center;
    zoom_animation_.start();
}

void TrackCanvasWidget::animateFitToScene() {
    const QPointF center = field_bounds_.center();
    user_navigated_ = false;
    animateView(fit_scale_, {center.x(), center.y()});
}

void TrackCanvasWidget::setSceneData(
    const CamProject& proj,
    const ForwardResult* fwd,
    const ReverseResult* rev,
    bool show_reverse_overlay,
    int edit_mode,
    int selected_row_1based,
    int anim_index) {
    const bool bounds_changed =
        (proj.xmin != project_.xmin || proj.xmax != project_.xmax ||
         proj.ymin != project_.ymin || proj.ymax != project_.ymax);
    project_ = proj;
    if (fwd) forward_ = *fwd;
    else forward_.reset();
    if (rev) reverse_ = *rev;
    else reverse_.reset();
    show_reverse_ = show_reverse_overlay;
    edit_mode_ = edit_mode;
    selected_row_1based_ = selected_row_1based;
    anim_index_ = anim_index;
    if (car_reference_view_) {
        if (const auto bounds = referenceBounds()) {
            if (*bounds != focus_animation_.endValue().toRectF()) fitToScene();
        } else {
            setCarReferenceView(false);
            emit carReferenceViewClosed();
        }
    } else if (!has_fitted_ || bounds_changed) {
        fitToScene();
    }
    update();
}

void TrackCanvasWidget::setShowReverseOverlay(bool show) {
    show_reverse_ = show;
    update();
}

void TrackCanvasWidget::setAnimationIndex(int idx) {
    anim_index_ = std::max(0, idx);
    update();
}

void TrackCanvasWidget::setAnimationPlaying(bool playing) {
    if (animation_playing_ == playing) return;
    animation_playing_ = playing;
    update();
}

void TrackCanvasWidget::setAiGradientStep(std::optional<double> step) {
    ai_gradient_step_ = step;
    update();
}

QRectF TrackCanvasWidget::projectBounds() const {
    double x = project_.xmin, y = project_.ymin;
    double w = project_.xmax - x, h = project_.ymax - y;
    if (!(w > 0.0) || !std::isfinite(w)) { x = 0.0; w = 6000.0; }
    if (!(h > 0.0) || !std::isfinite(h)) { y = 0.0; h = 2000.0; }
    return {x, y, w, h};
}

std::optional<QRectF> TrackCanvasWidget::referenceBounds() const {
    if (!forward_ || forward_->front_route.empty() || forward_->driving_wheel.empty() ||
        forward_->driven_wheel.empty() || forward_->sensor_path.empty()) return std::nullopt;
    const Vec2 points[] = {forward_->front_route.front(), forward_->driving_wheel.front(),
                           forward_->driven_wheel.front(), forward_->sensor_path.front()};
    double xmin = points[0].x, xmax = xmin, ymin = points[0].y, ymax = ymin;
    for (const Vec2& point : points) {
        if (!point.is_finite()) return std::nullopt;
        xmin = std::min(xmin, point.x);
        xmax = std::max(xmax, point.x);
        ymin = std::min(ymin, point.y);
        ymax = std::max(ymax, point.y);
    }
    const double span = std::max(xmax - xmin, ymax - ymin);
    const double half = span > 2e-6 ? span : 200.0;
    return QRectF((xmin + xmax) * 0.5 - half, (ymin + ymax) * 0.5 - half,
                  2 * half, 2 * half);
}

void TrackCanvasWidget::setCarReferenceView(bool show) {
    if (car_reference_view_ == show) return;
    const auto target = show ? referenceBounds() : std::optional<QRectF>(projectBounds());
    if (!target) return;
    const Vec2 lo = screenToWorld(plot_rect_.bottomLeft());
    const Vec2 hi = screenToWorld(plot_rect_.topRight());
    const QRectF start(lo.x, lo.y, hi.x - lo.x, hi.y - lo.y);
    car_reference_view_ = show;
    zoom_animation_.stop();
    focus_animation_.stop();
    const double a = std::max(1.0, std::max(start.width(), start.height()));
    const double b = std::max(1.0, std::max(target->width(), target->height()));
    const int frames = static_cast<int>(std::ceil(1.5 * (2.0 + std::min(a / b, b / a))));
    focus_animation_.setDuration(show ? 16 * frames : 300);
    focus_animation_.setStartValue(start);
    focus_animation_.setEndValue(*target);
    focus_animation_.start();
}

void TrackCanvasWidget::fitToScene() {
    zoom_animation_.stop();
    focus_animation_.stop();
    const QRectF bounds = car_reference_view_ ? referenceBounds().value_or(projectBounds()) : projectBounds();
    focus_animation_.setEndValue(bounds);
    fitBounds(bounds);
}

void TrackCanvasWidget::fitBounds(const QRectF& bounds) {
    field_bounds_ = bounds;
    available_rect_ = availablePlotRect();
    fit_scale_ = std::min(available_rect_.width() / bounds.width(), available_rect_.height() / bounds.height());
    const QPointF center = field_bounds_.center();
    view_center_ = {center.x(), center.y()};
    scale_ = fit_scale_;
    has_fitted_ = true;
    user_navigated_ = false;
    updatePlotGeometry();
    update();
}

QPointF TrackCanvasWidget::worldToScreen(const Vec2& p) const {
    const QPointF center = plot_rect_.center();
    return {center.x() + (p.x - view_center_.x) * scale_,
            center.y() - (p.y - view_center_.y) * scale_};
}

Vec2 TrackCanvasWidget::screenToWorld(const QPointF& s) const {
    const QPointF center = plot_rect_.center();
    return {view_center_.x + (s.x() - center.x()) / scale_,
            view_center_.y - (s.y() - center.y()) / scale_};
}

int TrackCanvasWidget::hitTestControlPoint(const QPointF& screen_pos, double radius_px) const {
    if (animation_playing_ || ai_gradient_step_ || show_reverse_ || car_reference_view_
        || !plotRect().contains(screen_pos.toPoint())) return -1;
    int best = -1;
    double best_d2 = radius_px * radius_px;
    QPointF previous;
    for (size_t i = 0; i < project_.control_points.size(); ++i) {
        const QPointF point = worldToScreen(project_.control_points[i]);
        const QPointF delta = screen_pos - point;
        const double d2 = QPointF::dotProduct(delta, delta);
        if (d2 <= best_d2) {
            best_d2 = d2;
            best = static_cast<int>(i);
        }
        if (i > 0) {
            const QPointF segment = point - previous;
            const double len2 = QPointF::dotProduct(segment, segment);
            if (len2 > 1e-12) {
                const double t = std::clamp(QPointF::dotProduct(screen_pos - previous, segment) / len2, 0.0, 1.0);
                const QPointF offset = screen_pos - (previous + t * segment);
                const double segment_d2 = QPointF::dotProduct(offset, offset);
                if (segment_d2 <= best_d2) {
                    best_d2 = segment_d2;
                    best = static_cast<int>(i) - (t <= 0.5 ? 1 : 0);
                }
            }
        }
        previous = point;
    }
    return best;
}

int TrackCanvasWidget::hitTestCheckpoint(const QPointF& screen_pos, double radius_px) const {
    int best = -1;
    double best_d2 = radius_px * radius_px;
    for (size_t i = 0; i < project_.checkpoints.size(); ++i) {
        const QPointF sp = worldToScreen({project_.checkpoints[i].x, project_.checkpoints[i].y});
        const double dx = sp.x() - screen_pos.x();
        const double dy = sp.y() - screen_pos.y();
        const double d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best = static_cast<int>(i);
        }
    }
    return best;
}

void TrackCanvasWidget::drawGrid(QPainter& p, const QRect&) const {
    const QRectF& frame = plot_rect_;
    const Vec2 lo = screenToWorld(frame.bottomLeft());
    const Vec2 hi = screenToWorld(frame.topRight());

    // Field lines stay 500 mm apart. Tick labels adapt separately on each axis.
    auto forTicks = [](double lo, double hi, double step, int limit, auto draw) {
        if (!(step > 0) || !std::isfinite(step) || (hi - lo) / step > limit) return;
        const double first = std::ceil(lo / step - 1e-12) * step;
        for (int i = 0; i <= limit; ++i) {
            const double v = first + i * step;
            if (v > hi + 1e-9) break;
            draw(v);
        }
    };
    p.save();
    p.setClipRect(frame);
    p.setPen(QPen(QColor(178, 178, 178), 1.0));
    forTicks(lo.x, hi.x, 500.0, 400, [&](double x) {
        const double at = worldToScreen({x, 0}).x();
        p.drawLine(QPointF(at, frame.top()), QPointF(at, frame.bottom()));
    });
    forTicks(lo.y, hi.y, 500.0, 400, [&](double y) {
        const double at = worldToScreen({0, y}).y();
        p.drawLine(QPointF(frame.left(), at), QPointF(frame.right(), at));
    });
    p.restore();

    p.save();
    QFont f = font();
    f.setBold(false);
    f.setPointSizeF(10.0 * std::clamp(width() / 720.0, 0.75, 1.0));
    p.setFont(f);
    p.setPen(QColor(60, 60, 60));
    const QFontMetricsF metrics(f);
    const double text_h = metrics.height() + 2;
    const double step_x = tickStep(hi.x - lo.x, static_cast<int>(frame.width() / 72));
    const double step_y = tickStep(hi.y - lo.y, static_cast<int>(frame.height() / 36));
    forTicks(lo.x, hi.x, step_x, 200, [&](double x) {
        const QString text = QString::number(x, 'g', 6);
        const double w = std::max(28.0, metrics.horizontalAdvance(text) + 8.0);
        const double left = std::max(frame.left(), std::min(worldToScreen({x, 0}).x() - w * 0.5, frame.right() - w));
        p.drawText(QRectF(left, frame.bottom() + 2, w, text_h), Qt::AlignCenter, text);
    });
    forTicks(lo.y, hi.y, step_y, 200, [&](double y) {
        const QString text = QString::number(y, 'g', 6);
        const double w = std::max(20.0, metrics.horizontalAdvance(text) + 6.0);
        const double at = worldToScreen({0, y}).y();
        p.drawText(QRectF(std::max(1.0, frame.left() - 10.0 - w), at - text_h / 2, w, text_h),
                   Qt::AlignRight | Qt::AlignVCenter, text);
    });
    p.restore();
}

void TrackCanvasWidget::drawPolyline(QPainter& p, std::span<const Vec2> pts, const QPen& pen) const {
    if (pts.size() < 2) return;
    const QPointF origin = worldToScreen({0.0, 0.0});
    QPainterPath path;
    path.reserve(static_cast<int>(pts.size()));
    bool connected = false;
    QPointF last;
    for (const Vec2& point : pts) {
        if (!point.is_finite()) {
            connected = false;
            continue;
        }
        const QPointF pixel(origin.x() + point.x * scale_, origin.y() - point.y * scale_);
        if (connected) {
            if (&point != &pts.back() && (pixel - last).manhattanLength() < 0.35) continue;
            path.lineTo(pixel);
        } else {
            path.moveTo(pixel);
            connected = true;
        }
        last = pixel;
    }
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    p.drawPath(path);
}

void TrackCanvasWidget::drawCarSilhouette(QPainter& p, const Vec2& front, const Vec2& drive,
                                         const Vec2& driven, const Vec2& sensor,
                                         const Vec2& front_direction, const Vec2& body_direction) const {
    if (!front.is_finite() || !drive.is_finite() || !driven.is_finite() || !sensor.is_finite()) return;
    const QPointF pf = worldToScreen(front);
    const QPointF drive_px = worldToScreen(drive);
    const QPointF driven_px = worldToScreen(driven);
    const QPointF body_axis(body_direction.x, -body_direction.y);
    const QPointF right_axis(body_direction.y, body_direction.x);
    const QPointF rear_axis = pf + project_.driving_y * scale_ * body_axis;
    const QPointF driven_joint = rear_axis + project_.driven_x * scale_ * right_axis;

    p.setPen(QPen(Qt::black, 1.0));
    p.drawLine(pf, rear_axis);
    p.drawLine(rear_axis + std::min({0.0, project_.driving_x, project_.driven_x}) * scale_ * right_axis,
               rear_axis + std::max({0.0, project_.driving_x, project_.driven_x}) * scale_ * right_axis);
    p.drawLine(driven_joint, driven_px);

    auto drawWheel = [&](QPointF center, const QPointF& direction, double diameter) {
        const QPointF length = 0.5 * diameter * scale_ * direction;
        const QPointF thickness = 2.5 * scale_ * QPointF(-direction.y(), direction.x());
        p.setPen(QPen(Qt::black, 1.0));
        p.setBrush(QColor(13, 13, 13));
        p.drawPolygon(QPolygonF{center + length + thickness, center + length - thickness,
                                center - length - thickness, center - length + thickness});
    };
    const double rear_diameter = project_.dh > 0 ? project_.dh : 100.0;
    drawWheel(drive_px, body_axis, rear_diameter);
    drawWheel(driven_px, body_axis, rear_diameter);
    drawWheel(pf, QPointF(front_direction.x, -front_direction.y), 60.0);
    p.setPen(QPen(Qt::black, 1.2));
    p.setBrush(QColor(230, 26, 26));
    p.drawEllipse(worldToScreen(sensor), 9.0 * scale_, 9.0 * scale_);
}

void TrackCanvasWidget::drawCheckpoints(QPainter& p) const {
    // The two target diameters are field dimensions in mm.
    p.setPen(QPen(Qt::black, 1.0));
    p.setBrush(Qt::NoBrush);
    for (const auto& cp : project_.checkpoints) {
        if (cp.is_active()) {
            p.drawEllipse(worldToScreen({cp.x, cp.y}), 150.0 * scale_, 150.0 * scale_);
        }
    }
    for (const auto& cp : project_.checkpoints) {
        if (cp.is_active()) {
            p.setPen(QPen(Qt::black, 1.0));
            p.setBrush(Qt::red);
        } else {
            p.setPen(QPen(QColor(0, 0, 0, 77), 1.0));
            p.setBrush(Qt::NoBrush);
        }
        p.drawEllipse(worldToScreen({cp.x, cp.y}), 15.0 * scale_, 15.0 * scale_);
    }
}

void TrackCanvasWidget::drawLegend(QPainter& p, const QRectF& pr) const {
    struct Entry { QString label; QColor color; Qt::PenStyle style; };
    const Entry entries[] = {
        {QStringLiteral("传感器轨迹"), Qt::red, Qt::SolidLine},
        {QStringLiteral("前轮轨迹"), Qt::black, Qt::SolidLine},
        {QStringLiteral("主动轮轨迹"), Qt::blue, Qt::SolidLine},
        {QStringLiteral("从动轮轨迹"), Qt::blue, Qt::DashDotLine},
        {QStringLiteral("控制点曲线"), QColor(0, 179, 0), Qt::SolidLine},
        {QStringLiteral("AI梯度方向"), QColor(255, 128, 255), Qt::SolidLine}
    };
    const bool show_gradient = ai_gradient_step_.has_value() && !project_.gradient.empty() &&
                               project_.gradient.size() == project_.control_points.size();
    const int count = (animation_playing_ || show_reverse_) ? 4 : (show_gradient ? 6 : 5);
    const double ui_scale = std::clamp(width() / 720.0, 0.75, 1.0);
    QFont lf = font();
    lf.setPointSizeF(8.0 * ui_scale);
    lf.setWeight(QFont::Normal);
    p.setFont(lf);
    const QFontMetricsF fm(lf);
    double text_w = 0.0;
    for (int i = 0; i < count; ++i) {
        text_w = std::max(text_w, fm.horizontalAdvance(entries[i].label));
    }
    const double line_w = 40.0 * ui_scale;
    const double pad_x = 4.0 * ui_scale;
    const double pad_y = 2.0 * ui_scale;
    const double gap = 5.0 * ui_scale;
    const double row_h = std::max(12.0 * ui_scale, fm.ascent() + fm.descent() + 1.0);
    const double box_w = pad_x * 2.0 + line_w + gap + text_w;
    const double box_h = pad_y * 2.0 + count * row_h;
    const QRectF box(std::max(pr.x() + 2.0, pr.x() + pr.width() - 8.0 - box_w),
                     std::max(pr.y() + 2.0, std::min(pr.y() + 4.0, pr.y() + pr.height() - 2.0 - box_h)),
                     box_w, box_h);
    p.setPen(QPen(Qt::black, 1.0));
    p.setBrush(Qt::white);
    p.drawRect(box);
    const double x = box.left() + pad_x;
    for (int i = 0; i < count; ++i) {
        const double top = box.top() + pad_y + i * row_h;
        const double y = top + row_h * 0.5;
        p.setPen(QPen(entries[i].color, 1.0, entries[i].style));
        p.drawLine(QPointF(x, y), QPointF(x + line_w, y));
        if (i == 4) {
            p.setBrush(Qt::white);
            p.drawEllipse(QPointF(x + line_w * 0.5, y), 3.0 * ui_scale, 3.0 * ui_scale);
        }
        p.setPen(Qt::black);
        p.drawText(QRectF(x + line_w + gap, top, text_w + 1.0, row_h),
                   Qt::AlignLeft | Qt::AlignVCenter, entries[i].label);
    }
}

void TrackCanvasWidget::drawCheckpointLabels(QPainter& p, const QRect& pr) const {
    QPointF centroid;
    size_t active_count = 0;
    for (const auto& cp : project_.checkpoints) {
        if (cp.is_active()) {
            centroid += worldToScreen({cp.x, cp.y});
            ++active_count;
        }
    }
    if (!active_count) return;
    centroid /= static_cast<double>(active_count);
    const double ui_scale = std::clamp(width() / 720.0, 0.75, 1.0);
    QFont lf = font();
    lf.setWeight(QFont::Normal);
    lf.setPointSizeF(8.0 * ui_scale);
    p.setFont(lf);
    const QFontMetricsF fm(lf);
    const QRectF bounds = QRectF(pr).adjusted(4.0, 4.0, -4.0, -4.0);
    const QRectF outer = availablePlotRect();
    const QRectF reserved(outer.right() - 190.0 * ui_scale, outer.top() + 2.0 * ui_scale,
                          188.0 * ui_scale, 100.0 * ui_scale);
    std::vector<QRectF> placed;
    size_t active_index = 0;
    for (size_t i = 0; i < project_.checkpoints.size(); ++i) {
        const auto& cp = project_.checkpoints[i];
        if (!cp.is_active()) continue;
        const size_t ordinal = active_index++;
        if (animation_playing_ && forward_ && ordinal < forward_->matched_route_indices.size() &&
            anim_index_ < forward_->matched_route_indices[ordinal]) continue;
        const QPointF pos = worldToScreen({cp.x, cp.y});
        QPointF direction;
        if (forward_ && forward_->matched_route_indices.size() == active_count && forward_->sensor_path.size() > 1) {
            const auto& sensor = forward_->sensor_path;
            const auto k = static_cast<size_t>(forward_->matched_route_indices[ordinal]);
            if (k < sensor.size() && k < forward_->steer_rad.size()) {
                size_t lo = k == 0 ? 0 : k - 1;
                size_t hi = std::min(k + 1, sensor.size() - 1);
                if (ordinal == 0) { lo = 0; hi = 1; }
                else if (ordinal + 1 == active_count) { lo = sensor.size() - 2; hi = sensor.size() - 1; }
                const Vec2 tangent = sensor[hi] - sensor[lo];
                const double steer = forward_->steer_rad[k];
                if (tangent.norm() > 0.0 && steer != 0.0) {
                    // The forward evaluator places the label guide 320 mm along the signed normal.
                    const double offset = std::copysign(320.0, steer) / tangent.norm();
                    direction = worldToScreen({cp.x - tangent.y * offset, cp.y + tangent.x * offset}) - pos;
                }
            }
        }
        if (std::hypot(direction.x(), direction.y()) < 1e-6) direction = pos - centroid;
        if (std::hypot(direction.x(), direction.y()) < 1e-6) direction = QPointF(0.0, -1.0);
        const double angle = std::atan2(direction.y(), direction.x());
        const QString label = cp.name.empty() ? QString::number(i + 1)
            : QStringLiteral("%1.%2").arg(i + 1).arg(QString::fromStdString(cp.name));
        const double w = fm.horizontalAdvance(label) + 8.0;
        const double h = fm.height() + 2.0;
        const auto constrained = [&](double x, double y) {
            return QRectF(std::clamp(x, bounds.left(), std::max(bounds.left(), bounds.right() - w)),
                          std::clamp(y, bounds.top(), std::max(bounds.top(), bounds.bottom() - h)), w, h);
        };
        QRectF best;
        double best_cost = std::numeric_limits<double>::infinity();
        for (int ring = 0; ring < 3; ++ring) {
            for (int octant = 0; octant < 8; ++octant) {
                const double theta = angle + octant * kPi / 4.0;
                const double dx = std::cos(theta);
                const double dy = std::sin(theta);
                const double edge = 0.5 * std::min(w / std::max(1e-6, std::abs(dx)),
                                                   h / std::max(1e-6, std::abs(dy)));
                const double distance = edge + 8.0 * ui_scale + ring * (h + 4.0);
                QRectF candidate = constrained(pos.x() + distance * dx - w * 0.5,
                                                pos.y() + distance * dy - h * 0.5);
                if (candidate.intersects(reserved)) {
                    const QRectF left = constrained(reserved.left() - 4.0 - w, candidate.top());
                    const QRectF below = constrained(candidate.left(), reserved.bottom() + 4.0);
                    const auto delta = [&](const QRectF& c) {
                        const QPointF d = c.center() - pos;
                        return d.x() * d.x() + d.y() * d.y();
                    };
                    if (!below.intersects(reserved) && (left.intersects(reserved) || delta(below) < delta(left))) {
                        candidate = below;
                    } else {
                        candidate = left;
                    }
                }
                double cost = (distance + octant) * 0.02;
                if (distance > 180.0 * ui_scale) cost += 5000.0;
                if (candidate.intersects(reserved)) cost += 100000.0;
                for (const auto& other : placed) {
                    const QRectF overlap = candidate.intersected(other);
                    cost += 2.0 * overlap.width() * overlap.height();
                }
                if (cost < best_cost) {
                    best_cost = cost;
                    best = candidate;
                }
            }
        }
        const auto collides = [&](const QRectF& r) {
            return r.intersects(reserved) || std::any_of(placed.begin(), placed.end(),
                [&](const QRectF& other) { return r.intersects(other); });
        };
        if (collides(best)) {
            for (int row = 1; row <= 60; ++row) {
                bool found = false;
                for (const int sign : {1, -1}) {
                    const QRectF next = constrained(best.left(), best.top() + sign * row * (h + 4.0));
                    if (!collides(next)) {
                        best = next;
                        found = true;
                        break;
                    }
                }
                if (found) break;
            }
        }
        placed.push_back(best);
        p.setPen(QPen(QColor(90, 90, 90, 180), 1.0));
        p.drawLine(pos, best.center());
        p.setPen(QPen(QColor(90, 90, 90, 200), 1.0));
        p.setBrush(QColor(255, 255, 255, 235));
        p.drawRoundedRect(best, 2.0, 2.0);
        p.setPen(QColor(35, 35, 35));
        p.drawText(best, Qt::AlignCenter, label);
    }
}

void TrackCanvasWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    p.fillRect(rect(), QColor(255, 255, 255));
    p.setPen(QPen(QColor(125, 125, 125), 1.0));
    p.drawRect(rect().adjusted(0, 0, -1, -1));

    const QRect pr = plotRect();

    const double font_scale = std::clamp(width() / 720.0, 0.75, 1.0);
    QFont tf = font();
    tf.setBold(true);
    tf.setPointSizeF(12.0 * font_scale);
    p.setFont(tf);
    p.setPen(QColor(0, 0, 0));
    p.drawText(QRectF(pr.left(), pr.top() - 24, pr.width(), 20), Qt::AlignCenter, QStringLiteral("场地"));

    p.save();
    p.setClipRect(pr);
    drawCheckpoints(p);
    p.restore();
    drawGrid(p, pr);

    p.save();
    p.setClipRect(pr);

    // The control polygon remains visible while the forward result is at rest.
    if (!show_reverse_ && !animation_playing_ && !project_.control_points.empty()) {
        const QPen control_pen(QColor(0, 179, 0), 1);
        drawPolyline(p, project_.control_points, control_pen);
        p.setPen(control_pen);
        p.setBrush(Qt::white);
        for (const Vec2& point : project_.control_points) {
            p.drawEllipse(worldToScreen(point), 3.0, 3.0);
        }
    }

    auto drawRun = [&](const auto& run) {
        const size_t n = run.front_route.size();
        if (n == 0) return;
        size_t frame = 0;
        if (animation_playing_) {
            frame = std::min(static_cast<size_t>(std::max(0, anim_index_)), n - 1);
        }

        auto drawTrajectory = [&](const std::vector<Vec2>& points, const QColor& color, bool dashed = false) {
            std::span<const Vec2> visible(points);
            if (animation_playing_ && !visible.empty()) {
                const size_t count = static_cast<size_t>(std::llround(double(frame + 1) / n * visible.size()));
                visible = visible.first(std::clamp(count, size_t{1}, visible.size()));
            }
            QPen pen(color, 1.2, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin);
            if (dashed) pen.setDashPattern({7.0, 4.0});
            drawPolyline(p, visible, pen);
        };
        drawTrajectory(run.driven_wheel, Qt::blue, true);
        drawTrajectory(run.driving_wheel, Qt::blue);
        drawTrajectory(run.front_route, Qt::black);
        drawTrajectory(run.sensor_path, Qt::red);

        auto drawCar = [&](size_t k) {
            if (k >= run.rear_center.size() || k >= run.driving_wheel.size() ||
                k >= run.driven_wheel.size() || k >= run.sensor_path.size()) return;
            const double angle = project_.vc_angle * kPi / 180.0;
            Vec2 axis{std::cos(angle), std::sin(angle)};
            Vec2 wheel_axis = axis;
            if (k > 0) {
                Vec2 longitudinal = run.front_route[k] - run.rear_center[k];
                if (project_.driving_y > 0.0) longitudinal = longitudinal * -1.0;
                const double length = longitudinal.norm();
                if (length > 1e-9) axis = longitudinal * (1.0 / length);
                wheel_axis = axis;
                if (k + 1 < n) {
                    const Vec2 tangent = run.front_route[k + 1] - run.front_route[k];
                    const double tangent_length = tangent.norm();
                    if (tangent_length > 1e-9) wheel_axis = tangent * (1.0 / tangent_length);
                }
            }
            drawCarSilhouette(p, run.front_route[k], run.driving_wheel[k], run.driven_wheel[k],
                              run.sensor_path[k], wheel_axis, axis);
        };
        drawCar(frame);
        if (!animation_playing_ && n > 1 && (run.front_route.front() - run.front_route.back()).norm() > 200.0) {
            drawCar(n - 1);
        }
    };
    if (show_reverse_ && reverse_) {
        drawRun(*reverse_);
    } else if (forward_) {
        drawRun(*forward_);
    } else {
        QFont hint = font();
        hint.setPointSizeF(10.0 * font_scale);
        p.setFont(hint);
        p.setPen(QColor(120, 120, 120));
        p.drawText(pr, Qt::AlignCenter, QStringLiteral("评估后显示"));
    }

    if (!show_reverse_ && !animation_playing_ && ai_gradient_step_ &&
        project_.gradient.size() == project_.control_points.size()) {
        // Each consecutive tip is joined by the preview stroke as in the V2 plot.
        QPainterPath path;
        for (size_t i = 0; i < project_.control_points.size(); ++i) {
            const Vec2& point = project_.control_points[i];
            const QPointF tip = worldToScreen(point + project_.gradient[i] * *ai_gradient_step_);
            if (i == 0) path.moveTo(tip);
            else path.lineTo(tip);
            path.lineTo(worldToScreen(point));
            path.lineTo(tip);
        }
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QColor(255, 128, 255), 1.2));
        p.drawPath(path);
    }

    drawCheckpointLabels(p, pr);
    p.restore();

    // Crisp pure black plot frame border
    p.setPen(QPen(QColor(0, 0, 0), 1.0));
    p.setBrush(Qt::NoBrush);
    p.drawRect(pr);

    // Axis titles ("X/mm" bottom centered, rotated "Y/mm" on left)
    QFont af = font();
    af.setPointSizeF(10.0 * font_scale);
    p.setFont(af);
    p.setPen(Qt::black);
    p.drawText(QRectF(pr.left(), std::min(pr.bottom() + 22, height() - 24), pr.width(), 22),
               Qt::AlignCenter, QStringLiteral("X/mm"));

    p.save();
    p.translate(12, pr.center().y());
    p.rotate(-90.0);
    p.drawText(QRectF(-80, -12, 160, 22), Qt::AlignCenter, QStringLiteral("Y/mm"));
    p.restore();
    drawLegend(p, availablePlotRect());
}

void TrackCanvasWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (!has_fitted_ || !user_navigated_) {
        fitToScene();
        return;
    }
    zoom_animation_.stop();
    available_rect_ = availablePlotRect();
    fit_scale_ = std::min(available_rect_.width() / field_bounds_.width(),
                          available_rect_.height() / field_bounds_.height());
    scale_ = std::clamp(scale_, fit_scale_, 20.0 * fit_scale_);
    updatePlotGeometry();
}

void TrackCanvasWidget::wheelEvent(QWheelEvent* event) {
    const QPointF cursor = event->position();
    int delta = event->angleDelta().y();
    if (delta == 0) delta = event->pixelDelta().y() * 8;
    if (delta == 0 || !plot_rect_.contains(cursor) || drag_cp_index_ >= 0 || panning_ || car_reference_view_ ||
        focus_animation_.state() == QAbstractAnimation::Running) {
        event->ignore();
        return;
    }

    const double previous = zoom_animation_.state() == QAbstractAnimation::Running ? zoom_target_scale_ : scale_;
    const double target = std::clamp(previous * std::pow(1.15, delta / 120.0), fit_scale_, 20.0 * fit_scale_);
    if (target <= fit_scale_ * (1.0 + 1e-9)) {
        animateFitToScene();
    } else if (target != previous) {
        const Vec2 anchor = screenToWorld(cursor);
        const QPointF center = plot_rect_.center();
        // Keep the pointer's fractional position within each visible world interval.
        const double target_w = std::min(field_bounds_.width(), available_rect_.width() / target);
        const double target_h = std::min(field_bounds_.height(), available_rect_.height() / target);
        const Vec2 next{anchor.x - (cursor.x() - center.x()) / plot_rect_.width() * target_w,
                        anchor.y + (cursor.y() - center.y()) / plot_rect_.height() * target_h};
        user_navigated_ = true;
        animateView(target, next);
    }
    event->accept();
}

void TrackCanvasWidget::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::RightButton && (drag_cp_index_ >= 0 || panning_)) {
        cancelControlDrag();
        panning_ = false;
        unsetCursor();
        event->accept();
        return;
    }
    if (event->button() != Qt::LeftButton || !plotRect().contains(event->position().toPoint()) || car_reference_view_) {
        QWidget::mousePressEvent(event);
        return;
    }

    zoom_animation_.stop();
    const int hit = hitTestControlPoint(event->position());
    if (hit >= 0) {
        drag_cp_index_ = hit;
        setFocus(Qt::MouseFocusReason);
        setCursor(Qt::ClosedHandCursor);
        emit controlPointSelected(hit + 1);
        const Vec2 point = screenToWorld(event->position());
        emit controlPointDragAction(hit, point.x, point.y, 0);
        event->accept();
        return;
    }
    const int checkpoint = hitTestCheckpoint(event->position());
    if (checkpoint >= 0) {
        emit checkpointSelected(checkpoint + 1);
        event->accept();
        return;
    }
    if (!animation_playing_ && !show_reverse_ && scale_ > fit_scale_ * 1.000000001) {
        panning_ = true;
        last_pan_pos_ = event->position();
        setCursor(Qt::ClosedHandCursor);
        event->accept();
        return;
    }
    QWidget::mousePressEvent(event);
}

void TrackCanvasWidget::mouseMoveEvent(QMouseEvent* event) {
    const Vec2 w = screenToWorld(event->position());
    emit cursorWorldMoved(w.x, w.y, plotRect().contains(event->position().toPoint()));
    if (drag_cp_index_ >= 0) {
        emit controlPointDragAction(drag_cp_index_, w.x, w.y, 1);
        event->accept();
        return;
    }
    if (panning_) {
        const QPointF d = event->position() - last_pan_pos_;
        last_pan_pos_ = event->position();
        view_center_.x -= d.x() / scale_;
        view_center_.y += d.y() / scale_;
        clampViewCenter();
        user_navigated_ = true;
        update();
        event->accept();
        return;
    }

    const bool inside = plotRect().contains(event->position().toPoint());
    const int hot = inside && !car_reference_view_ ? hitTestControlPoint(event->position()) : -1;
    if (hot != hover_cp_index_) {
        hover_cp_index_ = hot;
        update();
    }
    if (hot >= 0) setCursor(Qt::OpenHandCursor);
    else if (inside && user_navigated_ && !animation_playing_ && !show_reverse_ && !car_reference_view_) {
        const bool can_pan_x = plot_rect_.width() / scale_ < field_bounds_.width() - 1e-9;
        const bool can_pan_y = plot_rect_.height() / scale_ < field_bounds_.height() - 1e-9;
        if (can_pan_x && can_pan_y) setCursor(Qt::SizeAllCursor);
        else if (can_pan_x) setCursor(Qt::SizeHorCursor);
        else if (can_pan_y) setCursor(Qt::SizeVerCursor);
        else unsetCursor();
    } else unsetCursor();
}

void TrackCanvasWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && drag_cp_index_ >= 0) {
        const int index = drag_cp_index_;
        drag_cp_index_ = -1;
        unsetCursor();
        const Vec2 w = screenToWorld(event->position());
        emit controlPointDragAction(index, w.x, w.y, 2);
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && panning_) {
        panning_ = false;
        unsetCursor();
        event->accept();
        return;
    }
    QWidget::mouseReleaseEvent(event);
}

void TrackCanvasWidget::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && plotRect().contains(event->position().toPoint())) {
        if (car_reference_view_) {
            setCarReferenceView(false);
            emit carReferenceViewClosed();
        } else if (!animation_playing_ && !show_reverse_ && hitTestControlPoint(event->position()) < 0) {
            panning_ = false;
            animateFitToScene();
        } else {
            QWidget::mouseDoubleClickEvent(event);
            return;
        }
        event->accept();
        return;
    }
    QWidget::mouseDoubleClickEvent(event);
}

void TrackCanvasWidget::cancelControlDrag() {
    if (drag_cp_index_ < 0) return;
    const int index = drag_cp_index_;
    drag_cp_index_ = -1;
    unsetCursor();
    emit controlPointDragAction(index, 0.0, 0.0, 3);
    update();
}

void TrackCanvasWidget::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape && drag_cp_index_ >= 0) {
        cancelControlDrag();
        event->accept();
        return;
    }
    QWidget::keyPressEvent(event);
}

void TrackCanvasWidget::leaveEvent(QEvent* event) {
    QWidget::leaveEvent(event);
    hover_cp_index_ = -1;
    unsetCursor();
    update();
    emit cursorWorldMoved(0.0, 0.0, false);
}

} // namespace cam::gui
