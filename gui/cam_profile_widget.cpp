#include "gui/cam_profile_widget.h"

#include <QFontMetricsF>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>

#include <algorithm>
#include <cmath>

namespace cam::gui {

namespace {

double quant_01(double v) {
    return std::round(v * 10.0) * 0.1;
}

double chartScale(int width) {
    return std::clamp(width / 720.0, 0.75, 1.0);
}

QFont chartFont(const QWidget& widget, double size, bool bold = false) {
    QFont font = widget.font();
    font.setPointSizeF(size * chartScale(widget.width()));
    font.setBold(bold);
    return font;
}

double tickStep(double span, int target) {
    const double raw = span / std::max(2, target);
    const double decade = std::pow(10.0, std::floor(std::log10(raw)));
    for (double multiplier : {1.0, 2.0, 5.0}) {
        if (raw <= multiplier * decade) return multiplier * decade;
    }
    return 10.0 * decade;
}

} // namespace

CamProfileWidget::CamProfileWidget(QWidget* parent) : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumHeight(180);
    setObjectName(QStringLiteral("CamOrCarPlot"));
}

QRect CamProfileWidget::plotRect() const {
    QFont tick_font = chartFont(*this, 10);
    tick_font.setFamily(QStringLiteral("Microsoft YaHei UI"));
    const int left = std::max(52, qRound(QFontMetricsF(tick_font).horizontalAdvance(QStringLiteral("-00000")) + 20));
    const QRect area(left, 30, std::max(1, width() - left - 24), std::max(1, height() - 76));
    if (display_mode_ == 1) return area;
    const int side = std::min(area.width(), area.height());
    return QRect(area.x() + (area.width() - side) / 2, area.y() + (area.height() - side) / 2, side, side);
}

void CamProfileWidget::setCamData(const CamProject& proj, const ForwardResult* fwd, int anim_index, bool reverse) {
    project_ = proj;
    reverse_ = reverse;
    anim_index_ = anim_index;
    theoretical_.clear();
    actual_.clear();
    matched_.clear();
    crossings_.clear();
    front_steer_ = 0.0;
    has_car_ = fwd && !fwd->front_route.empty() && !fwd->driving_wheel.empty() &&
               !fwd->driven_wheel.empty() && !fwd->sensor_path.empty();
    if (fwd) {
        theoretical_ = fwd->theo_cam;
        actual_ = fwd->actual_cam;
        if (!reverse) {
            matched_ = fwd->matched_route_indices;
            crossings_ = fwd->crossing_flags;
        }
        if (!fwd->steer_rad.empty()) front_steer_ = fwd->steer_rad.front();
    }
    cam_extent_ = std::max(1.0, project_.d * 0.5);
    for (const Vec2& point : theoretical_) {
        if (point.is_finite()) cam_extent_ = std::max({cam_extent_, std::abs(point.x), std::abs(point.y)});
    }
    if (!reverse && !theoretical_.empty()) cam_extent_ += project_.r;
    cam_extent_ = std::max(cam_extent_, 10.0);
    fitToProfile();
}

void CamProfileWidget::setAnimationIndex(int idx) {
    anim_index_ = idx;
    if (display_mode_ == 0 && !reverse_) update();
}

void CamProfileWidget::setDisplayMode(int mode) {
    const int next = mode == 1 ? 1 : 0;
    if (display_mode_ == next) return;
    cancelDrag();
    display_mode_ = next;
    hover_part_ = 0;
    setObjectName(next ? QStringLiteral("CarReferencePlot") : QStringLiteral("CamOrCarPlot"));
    unsetCursor();
    fitToProfile();
}

void CamProfileWidget::updateTransform() {
    if (drag_part_ > 0) return; // Keep the same body coordinates throughout a drag.
    const QRectF plot(plotRect());
    if (display_mode_ == 0) {
        center_ = {};
        view_origin_ = plot.center();
        scale_ = plot.width() / (2.0 * cam_extent_);
        return;
    }
    const double s = chartScale(width());
    const QRectF inner = plot.adjusted(48 * s, 12 * s, -48 * s, -32 * s);
    const double diameter = project_.dh > 0.0 ? project_.dh : 100.0;
    const double radius = 0.5 * std::max(60.0, diameter);
    const double xmin = std::min({0.0, project_.driving_x, project_.driven_x, project_.sensor_x});
    const double xmax = std::max({0.0, project_.driving_x, project_.driven_x, project_.sensor_x});
    const double ymin = std::min({0.0, project_.driving_y, project_.driven_y, project_.sensor_y});
    const double ymax = std::max({0.0, project_.driving_y, project_.driven_y, project_.sensor_y});
    center_ = {(xmin + xmax) * 0.5, (ymin + ymax) * 0.5};
    view_origin_ = inner.center();
    scale_ = std::min(std::max(1.0, inner.width()) / (xmax - xmin + 2 * radius),
                      std::max(1.0, inner.height()) / (ymax - ymin + 2 * radius));
}

void CamProfileWidget::fitToProfile() {
    updateTransform();
    update();
}

QPointF CamProfileWidget::camToScreen(const Vec2& p) const {
    return view_origin_ + QPointF((p.x - center_.x) * scale_, (center_.y - p.y) * scale_);
}

Vec2 CamProfileWidget::screenToCam(const QPointF& s) const {
    return {center_.x + (s.x() - view_origin_.x()) / scale_,
            center_.y - (s.y() - view_origin_.y()) / scale_};
}

int CamProfileWidget::hitTestCarRefPart(const QPointF& pos) const {
    if (display_mode_ != 1 || !has_car_ || reverse_) return 0;
    const QPointF sensor = pos - camToScreen({project_.sensor_x, project_.sensor_y});
    if (std::hypot(sensor.x(), sensor.y()) <= 9.0 * scale_ + 3.0) return 3;
    const Vec2 wheels[] = {{project_.driving_x, project_.driving_y}, {project_.driven_x, project_.driven_y}};
    const double diameter = project_.dh > 0.0 ? project_.dh : 100.0;
    double closest = std::numeric_limits<double>::infinity();
    int part = 0;
    for (int i = 0; i < 2; ++i) {
        const QPointF offset = pos - camToScreen(wheels[i]);
        if (std::abs(offset.x()) <= 2.5 * scale_ + 3.0 &&
            std::abs(offset.y()) <= (diameter / 2.0) * scale_ + 3.0) {
            const double distance = QPointF::dotProduct(offset, offset);
            if (distance < closest) {
                closest = distance;
                part = i + 1;
            }
        }
    }
    return part;
}

void CamProfileWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), Qt::white);
    updateTransform();
    const QRect bounds = plotRect();
    if (display_mode_ == 0) paintCamMode(p, bounds);
    else paintCarRefMode(p, bounds);
}

void CamProfileWidget::paintCamMode(QPainter& p, const QRect& bounds) {
    const QRectF plot(bounds);
    const double s = chartScale(width());
    p.setFont(chartFont(*this, 12, true));
    p.setPen(Qt::black);
    p.drawText(QRectF(plot.left(), plot.top() - 24, plot.width(), 20), Qt::AlignCenter, QStringLiteral("凸轮"));
    if (theoretical_.empty() && actual_.empty()) {
        p.setPen(QColor(120, 120, 120));
        p.drawText(plot, Qt::AlignCenter, QStringLiteral("评估后显示"));
        return;
    }

    p.setBrush(Qt::NoBrush);
    p.drawRect(plot);
    const QPointF origin = camToScreen({});
    p.setPen(QColor(178, 178, 178));
    p.drawLine(QPointF(plot.left(), origin.y()), QPointF(plot.right(), origin.y()));
    p.drawLine(QPointF(origin.x(), plot.top()), QPointF(origin.x(), plot.bottom()));
    p.setPen(Qt::black);
    if (project_.d > 0) {
        const double radius = 0.5 * project_.d * scale_;
        p.drawEllipse(origin, radius, radius);
    }
    auto drawContour = [&](const std::vector<Vec2>& points, Qt::GlobalColor color) {
        QPolygonF line;
        line.reserve(static_cast<qsizetype>(points.size()));
        for (const Vec2& point : points) {
            if (point.is_finite()) line.append(camToScreen(point));
        }
        p.setPen(color);
        p.drawPolyline(line);
    };
    drawContour(theoretical_, Qt::blue);
    drawContour(actual_, Qt::red);

    const int n = static_cast<int>(std::min(theoretical_.size(), actual_.size()));
    if (!reverse_ && n > 0) {
        const int frame = anim_index_ < 0 ? n - 1 : std::min(anim_index_, n - 1);
        auto roller = [&](int index) {
            const QPointF contact = camToScreen(actual_[index]);
            const QPointF center = camToScreen(theoretical_[index]);
            p.setPen(Qt::red);
            p.drawLine(origin, contact);
            p.drawLine(contact, center);
            p.drawEllipse(center, project_.r * scale_, project_.r * scale_);
        };
        roller(frame);
        for (const int idx : matched_) {
            if (idx >= 0 && idx < frame) roller(idx);
        }
        const QRectF reservedLegend(plot.right() - 190 * s, plot.top() + 2, 188 * s, 82 * s);
        auto drawLabel = [&](const QPointF& location, double width, const QString& label) {
            QRectF box(0, 0, width, 20);
            box.moveCenter(location);
            box.moveLeft(std::clamp(box.left(), plot.left() + 2,
                                    std::max(plot.left() + 2, plot.right() - 2 - box.width())));
            box.moveTop(std::clamp(box.top(), plot.top() + 2,
                                   std::max(plot.top() + 2, plot.bottom() - 2 - box.height())));
            if (box.intersects(reservedLegend)) box.moveLeft(std::max(plot.left() + 2, reservedLegend.left() - box.width() - 2));
            p.drawText(box, Qt::AlignCenter, label);
        };
        p.setPen(Qt::black);
        p.setFont(chartFont(*this, 9));
        size_t active = 0;
        for (size_t row = 0; row < project_.checkpoints.size(); ++row) {
            const auto& cp = project_.checkpoints[row];
            if (!cp.is_active()) continue;
            if (active >= matched_.size()) break;
            const int idx = matched_[active++];
            if (idx < 0 || idx > frame) continue;
            const Vec2 point = theoretical_[idx];
            if (point.norm() <= 1e-12) continue;
            const QString label = cp.name.empty() ? QString::number(row + 1)
                : QStringLiteral("%1.%2").arg(row + 1).arg(QString::fromStdString(cp.name));
            double angle = std::atan2(point.y, point.x) * 180.0 / kPi;
            if (angle < 0) angle += 360.0;
            drawLabel(camToScreen(point * 0.95), 100, label);
            drawLabel(camToScreen(point * 0.80), 60, QString::number(angle, 'f', 2) + QChar(0xb0));
        }
        p.setPen(Qt::red);
        for (size_t i = 0; i < std::min(crossings_.size(), actual_.size()); ++i) {
            if (crossings_[i]) p.drawEllipse(camToScreen(actual_[i]), 3, 3);
        }
    }

    p.setPen(QColor(60, 60, 60));
    p.setFont(chartFont(*this, 10));
    const QFontMetricsF tickMetrics(p.font());
    const double step = tickStep(2.0 * cam_extent_, static_cast<int>(plot.width() / 72.0));
    const int ticks = static_cast<int>(std::floor((cam_extent_ + 1e-9) / step));
    for (int tick = -ticks; tick <= ticks; ++tick) {
        const double value = tick * step;
        const QPointF anchor = camToScreen({value, value});
        const QString label = QString::number(value, 'g', 4);
        const double textWidth = tickMetrics.horizontalAdvance(label);
        const double xw = std::min(plot.width(), std::max(28.0, textWidth + 8));
        const double left = std::clamp(anchor.x() - xw / 2, plot.left(), plot.right() - xw);
        p.drawText(QRectF(left, plot.bottom() + 2, xw, tickMetrics.height() + 2), Qt::AlignCenter, label);
        const double yw = std::max(24.0, textWidth + 6);
        p.drawText(QRectF(plot.left() - 10 - yw, anchor.y() - 7, yw, 14), Qt::AlignRight | Qt::AlignVCenter, label);
    }
    p.setFont(chartFont(*this, 12));
    p.drawText(QRectF(plot.left(), plot.bottom() + 22, plot.width(), 20), Qt::AlignCenter, QStringLiteral("X/mm"));
    p.save();
    p.translate(12, origin.y());
    p.rotate(-90);
    p.drawText(QRectF(-60, -12, 120, 20), Qt::AlignCenter, QStringLiteral("Y/mm"));
    p.restore();

    const QString labels[] = {QStringLiteral("理论凸轮轮廓曲线"), QStringLiteral("实际凸轮轮廓曲线")};
    p.setFont(chartFont(*this, 10));
    const QFontMetricsF fm(p.font());
    const double rowHeight = std::max(12 * s, fm.ascent() + fm.descent() + 1);
    const double lineLength = 40 * s, padX = 4 * s, padY = 2 * s, gap = 5 * s;
    const double w = 2 * padX + lineLength + gap + std::max(fm.horizontalAdvance(labels[0]), fm.horizontalAdvance(labels[1]));
    const QRectF legend(std::max(plot.left() + 2, plot.right() - 8 - w), plot.top() + 4, w, 2 * (rowHeight + padY));
    p.setPen(Qt::black);
    p.setBrush(Qt::white);
    p.drawRect(legend);
    for (int i = 0; i < 2; ++i) {
        const double y = legend.top() + padY + rowHeight * i;
        const QPointF lineStart(legend.left() + padX, y + 0.5 * rowHeight);
        p.setPen(i ? Qt::red : Qt::blue);
        p.drawLine(lineStart, lineStart + QPointF(lineLength, 0));
        p.setPen(Qt::black);
        p.drawText(QRectF(lineStart.x() + lineLength + gap, y, w - 2 * padX - lineLength - gap, rowHeight),
                   Qt::AlignLeft | Qt::AlignVCenter, labels[i]);
    }
}

void CamProfileWidget::paintCarRefMode(QPainter& p, const QRect& pr) {
    if (!has_car_) return;

    const double s = std::clamp(width() / 720.0, 0.75, 1.0);
    const QRectF area = QRectF(pr).adjusted(48 * s, 12 * s, -48 * s, -32 * s);
    QFont plot_font = font();
    plot_font.setBold(true);
    plot_font.setPointSizeF(12 * s);
    p.setFont(plot_font);
    p.setPen(Qt::black);
    p.drawText(QRectF(area.left(), area.top() - 24, area.width(), 20),
               Qt::AlignCenter, QStringLiteral("小车参数（前轮为原点）"));

    const Vec2 driver{project_.driving_x, project_.driving_y};
    const Vec2 idler{project_.driven_x, project_.driven_y};
    const Vec2 sensor{project_.sensor_x, project_.sensor_y};
    const QPointF origin = camToScreen({0, 0});
    const QColor ink(20, 20, 20);
    plot_font.setBold(false);
    plot_font.setPointSizeF(8 * s);
    p.setFont(plot_font);
    p.setPen(QPen(ink, 1.5));
    p.setBrush(Qt::NoBrush);
    auto draw_axis = [&](QPointF tip, QPointF direction) {
        p.drawLine(origin, tip);
        const double head = 9 * s;
        const QPointF base = tip - head * direction;
        const QPointF side(-direction.y() * head * 0.45, direction.x() * head * 0.45);
        p.drawLine(tip, base + side);
        p.drawLine(tip, base - side);
    };
    draw_axis({area.right() - 4, origin.y()}, {1, 0});
    draw_axis({origin.x(), area.top() + 4}, {0, -1});
    p.drawText(QPointF(area.right() - 12, origin.y() - 8), QStringLiteral("X"));
    p.drawText(QPointF(origin.x() + 8, area.top() + 14), QStringLiteral("Y"));
    p.drawText(origin + QPointF(-22, 16), QStringLiteral("O"));

    p.setPen(QPen(ink, 1));
    p.drawLine(camToScreen({std::min({0.0, driver.x, idler.x}), driver.y}),
               camToScreen({std::max({0.0, driver.x, idler.x}), driver.y}));
    p.drawLine(origin, camToScreen({0, driver.y}));
    p.drawLine(camToScreen({idler.x, driver.y}), camToScreen(idler));

    const double angle = front_steer_ * 180.0 / kPi;
    const double rear_diameter = project_.dh > 0 ? project_.dh : 100.0;
    auto draw_wheel = [&](QPointF center, double diameter, double degrees) {
        p.save();
        p.translate(center);
        p.rotate(degrees);
        p.setPen(QPen(ink, 1.2));
        p.setBrush(QColor(13, 13, 13));
        p.drawRect(QRectF(-2.5 * scale_, -0.5 * diameter * scale_, 5 * scale_, diameter * scale_));
        p.restore();
    };
    draw_wheel(origin, 60, angle);
    draw_wheel(camToScreen(driver), rear_diameter, 0);
    draw_wheel(camToScreen(idler), rear_diameter, 0);
    p.setPen(QPen(Qt::black, 1.2));
    p.setBrush(QColor(230, 26, 26));
    p.drawEllipse(camToScreen(sensor), 9 * scale_, 9 * scale_);

    auto keep_inside = [&](QRectF box, double margin) {
        const QRectF bounds = area.adjusted(margin, margin, -margin, -margin);
        box.moveLeft(std::clamp(box.left(), bounds.left(), std::max(bounds.left(), bounds.right() - box.width())));
        box.moveTop(std::clamp(box.top(), bounds.top(), std::max(bounds.top(), bounds.bottom() - box.height())));
        return box;
    };
    const QFontMetricsF fm(plot_font);
    auto caption = [&](QPointF point, QPointF offset, const QString& text) {
        QRectF box(0, 0, fm.horizontalAdvance(text) + 10, fm.height() + 3);
        box.moveCenter(point + s * offset);
        box = keep_inside(box, 2);
        p.setPen(QPen(QColor(90, 90, 90), 1));
        p.drawLine(point, box.center());
        p.setBrush(QColor(255, 255, 255, 238));
        p.drawRoundedRect(box, 2, 2);
        p.setPen(QColor(25, 25, 25));
        p.drawText(box, Qt::AlignCenter, text);
    };
    const QString names[] = {QStringLiteral("前轮"), QStringLiteral("主动轮"),
                             QStringLiteral("从动轮"), QStringLiteral("传感器")};
    const auto part_text = [&](int part, Vec2 pos) {
        return QStringLiteral("%1 (%2,%3)").arg(names[part]).arg(pos.x, 0, 'f', 1).arg(pos.y, 0, 'f', 1);
    };
    caption(origin, {-58, -22}, QStringLiteral("前轮 (0.0,0.0)  θ=%1°").arg(angle, 0, 'f', 1));
    caption(camToScreen(driver), {-54, 20}, part_text(1, driver));
    caption(camToScreen(idler), {54, 20}, part_text(2, idler));
    caption(camToScreen(sensor), {54, 12}, part_text(3, sensor));

    const int part = drag_part_ ? drag_part_ : hover_part_;
    if (part > 0 && part <= 3) {
        const QString text = drag_part_ ? QStringLiteral("松开完成 · 右键取消")
                                        : QStringLiteral("拖动%1 · 步长0.1mm").arg(names[part]);
        plot_font.setPointSizeF(9 * s);
        p.setFont(plot_font);
        const QFontMetricsF metrics(plot_font);
        const QPointF pointer = hover_pos_;
        QRectF box(0, 0, metrics.horizontalAdvance(text) + 14, metrics.height() + 8);
        box.moveTopLeft(pointer + QPointF(14, -10 - box.height()));
        if (box.right() > area.right() - 4) box.moveRight(pointer.x() - 14);
        if (box.top() < area.top() + 4) box.moveTop(pointer.y() + 14);
        box = keep_inside(box, 4);
        p.setPen(QPen(QColor(150, 120, 20), 1));
        p.setBrush(QColor(255, 246, 200, 245));
        p.drawRoundedRect(box, 3, 3);
        p.setPen(QColor(60, 50, 0));
        p.drawText(box, Qt::AlignCenter, text);
    }
}

void CamProfileWidget::cancelDrag() {
    if (drag_part_ == 0) return;
    const int part = drag_part_;
    drag_part_ = 0;
    hover_part_ = 0;
    releaseMouse();
    unsetCursor();
    emit carPartDragAction(part, 0, 0, 3);
    update();
}

void CamProfileWidget::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::RightButton && drag_part_) {
        cancelDrag();
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton) {
        updateTransform();
        const int part = hitTestCarRefPart(event->position());
        if (part > 0) {
            const Vec2 parts[] = {{project_.driving_x, project_.driving_y}, {project_.driven_x, project_.driven_y},
                                  {project_.sensor_x, project_.sensor_y}};
            const Vec2 start = parts[part - 1];
            grab_offset_ = start - screenToCam(event->position());
            drag_part_ = hover_part_ = part;
            hover_pos_ = event->position();
            setFocus(Qt::MouseFocusReason);
            grabMouse();
            setCursor(Qt::ClosedHandCursor);
            emit carPartDragAction(part, start.x, start.y, 0);
            update();
            event->accept();
            return;
        }
    }
    QWidget::mousePressEvent(event);
}

void CamProfileWidget::mouseMoveEvent(QMouseEvent* event) {
    hover_pos_ = event->position();
    if (drag_part_ > 0) {
        const Vec2 value = screenToCam(hover_pos_) + grab_offset_;
        emit carPartDragAction(drag_part_, quant_01(value.x), quant_01(value.y), 1);
        update();
        return;
    }
    const int previous = hover_part_;
    hover_part_ = hitTestCarRefPart(hover_pos_);
    if (hover_part_ > 0) setCursor(Qt::OpenHandCursor);
    else unsetCursor();
    if (previous || hover_part_) update();
    QWidget::mouseMoveEvent(event);
}

void CamProfileWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (drag_part_ > 0 && event->button() == Qt::LeftButton) {
        const Vec2 value = screenToCam(event->position()) + grab_offset_;
        const int part = drag_part_;
        drag_part_ = hover_part_ = 0;
        releaseMouse();
        unsetCursor();
        emit carPartDragAction(part, quant_01(value.x), quant_01(value.y), 2);
        update();
        event->accept();
        return;
    }
    QWidget::mouseReleaseEvent(event);
}

void CamProfileWidget::keyPressEvent(QKeyEvent* event) {
    if (drag_part_ && event->key() == Qt::Key_Escape) {
        cancelDrag();
        event->accept();
        return;
    }
    QWidget::keyPressEvent(event);
}

void CamProfileWidget::leaveEvent(QEvent* event) {
    if (!drag_part_) {
        hover_part_ = 0;
        unsetCursor();
        update();
    }
    QWidget::leaveEvent(event);
}

} // namespace cam::gui
