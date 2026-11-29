#include "gui/steer_plot_widget.h"

#include <QFontMetricsF>
#include <QPainter>

#include <algorithm>
#include <cmath>

namespace cam::gui {

namespace {

double tickStep(double span, int intervals) {
    const double target = span / std::max(2, intervals);
    const double decade = std::pow(10.0, std::floor(std::log10(target)));
    const double fraction = target / decade;
    double multiple = 1.0;
    if (fraction > 5.0) multiple = 10.0;
    else if (fraction > 2.0) multiple = 5.0;
    else if (fraction > 1.0) multiple = 2.0;
    return std::max(1e-12, multiple * decade);
}

} // namespace

SteerPlotWidget::SteerPlotWidget(QWidget* parent) : QWidget(parent) {
    setMinimumHeight(100);
    setObjectName(QStringLiteral("SteerPlot"));
}

void SteerPlotWidget::setPlotData(const ForwardResult* fwd, const ReverseResult* rev,
                                  bool show_reverse, int anim_index) {
    samples_.clear();
    cached_plot_rect_ = {};
    anim_index_ = anim_index;
    showing_reverse_ = show_reverse && rev && !rev->steer_rad.empty()
        && !rev->cum_driving_arc_mm.empty();
    if (showing_reverse_ || fwd) {
        const auto& angles = showing_reverse_ ? rev->steer_rad : fwd->steer_rad;
        const auto& arc = showing_reverse_ ? rev->cum_driving_arc_mm : fwd->cum_driving_arc_mm;
        const size_t count = std::min(angles.size(), arc.size());
        samples_.reserve(static_cast<qsizetype>(count));
        for (size_t i = 0; i < count; ++i) {
            const double degrees = angles[i] * 180.0 / kPi;
            if (!std::isfinite(degrees) || !std::isfinite(arc[i])) {
                samples_.clear();
                break;
            }
            samples_.append(QPointF(arc[i], degrees));
            if (i == 0) {
                min_steer_ = max_steer_ = degrees;
                max_arc_ = arc[i];
            } else {
                min_steer_ = std::min(min_steer_, degrees);
                max_steer_ = std::max(max_steer_, degrees);
                max_arc_ = std::max(max_arc_, arc[i]);
            }
        }
        if (max_arc_ < 1e-9) max_arc_ = 1.0;
        if (max_steer_ - min_steer_ < 1e-9) {
            min_steer_ -= 1.0;
            max_steer_ += 1.0;
        }
    }
    update();
}

void SteerPlotWidget::setAnimationIndex(int idx) {
    if (idx == anim_index_) return;
    anim_index_ = idx;
    update();
}

void SteerPlotWidget::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), Qt::white);

    // The original steering plot scales text with width, while keeping its margins in DIPs.
    const double scale = std::clamp(width() / 720.0, 0.75, 1.0);
    QFont ruler_font(QStringLiteral("Microsoft YaHei UI"));
    ruler_font.setPointSizeF(10.0 * scale);
    const double left = std::max(52.0, QFontMetricsF(ruler_font).horizontalAdvance(QStringLiteral("-00000")) + 20.0);
    const QRectF plot(left, 30.0, std::max(1.0, width() - left - 24.0), std::max(1, height() - 76));

    QFont text_font = font();
    text_font.setPointSizeF(12.0 * scale);
    text_font.setBold(true);
    painter.setFont(text_font);
    painter.setPen(Qt::black);
    painter.drawText(QRectF(plot.left(), plot.top() - 24, plot.width(), 20),
                     Qt::AlignCenter, QStringLiteral("前轮转角曲线"));
    if (samples_.size() < 2) {
        painter.setPen(QColor(120, 120, 120));
        painter.drawText(plot, Qt::AlignCenter, QStringLiteral("评估后显示"));
        return;
    }

    const double angle_range = max_steer_ - min_steer_;
    const auto map_y = [&](double angle) {
        return plot.bottom() - (angle - min_steer_) / angle_range * plot.height();
    };
    const auto map_x = [&](double arc) { return plot.left() + arc / max_arc_ * plot.width(); };
    if (cached_plot_rect_ != plot) {
        screen_points_.resize(samples_.size());
        for (qsizetype i = 0; i < samples_.size(); ++i) {
            screen_points_[i] = QPointF(map_x(samples_[i].x()), map_y(samples_[i].y()));
        }
        cached_plot_rect_ = plot;
    }

    painter.setBrush(Qt::NoBrush);
    painter.drawRect(plot);
    const double zero = map_y(0);
    if (showing_reverse_ || (zero >= plot.top() && zero <= plot.bottom())) {
        const double baseline = std::clamp(zero, plot.top(), plot.bottom());
        painter.drawLine(QLineF(plot.left(), baseline, plot.right(), baseline));
    }
    painter.setPen(QPen(Qt::blue, 1.0));
    painter.drawPolyline(screen_points_);

    // The parked marker is at the end of the forward route. Reverse mode only displays the curve.
    if (!showing_reverse_) {
        const qsizetype index = anim_index_ < 0 ? screen_points_.size() - 1 : anim_index_;
        if (index < screen_points_.size()) {
            const QPointF at_curve = screen_points_[index];
            const QPointF at_zero(at_curve.x(), zero);
            painter.setPen(QPen(Qt::red, 1.0));
            painter.setBrush(Qt::white);
            painter.drawLine(at_curve, at_zero);
            painter.drawEllipse(at_curve, 3, 3);
            painter.drawEllipse(at_zero, 3, 3);
        }
    }

    text_font.setBold(false);
    text_font.setPointSizeF(10 * scale);
    painter.setFont(text_font);
    const QFontMetricsF metrics(text_font);
    painter.setPen(QColor(60, 60, 60));
    const double x_step = tickStep(max_arc_, static_cast<int>(plot.width() / 72));
    for (int tick = 0; tick * x_step <= max_arc_ + 1e-9; ++tick) {
        const double value = tick * x_step;
        const QString label = QString::number(value, 'g', 6);
        const double box = std::min(plot.width(), std::max(28.0, metrics.horizontalAdvance(label) + 8.0));
        const double x = std::clamp(map_x(value) - box / 2, plot.left(), plot.right() - box);
        painter.drawText(QRectF(x, plot.bottom() + 2, box, metrics.height() + 2), Qt::AlignCenter, label);
    }
    const double y_step = tickStep(angle_range, static_cast<int>(plot.height() / 36));
    const double first_tick = std::ceil(min_steer_ / y_step) * y_step;
    for (int tick = 0; first_tick + tick * y_step <= max_steer_ + 1e-9; ++tick) {
        const double value = first_tick + tick * y_step;
        const QString label = QString::number(value, 'g', 6);
        const double box = std::max(26.0, metrics.horizontalAdvance(label) + 6.0);
        painter.drawText(QRectF(plot.left() - 10 - box, map_y(value) - 7, box, 14),
                         Qt::AlignRight | Qt::AlignVCenter, label);
    }
    painter.drawText(QRectF(plot.left(), plot.bottom() + 22, plot.width(), 20),
                     Qt::AlignCenter, QStringLiteral("路程/mm"));
    painter.save();
    painter.translate(12, plot.center().y());
    painter.rotate(-90);
    painter.drawText(QRectF(-60, -12, 120, 20), Qt::AlignCenter, QStringLiteral("度/°"));
    painter.restore();

    text_font.setPointSizeF(8 * scale);
    painter.setFont(text_font);
    const QFontMetricsF legend_metrics(text_font);
    const QString legend = QStringLiteral("左转为正，右转为负");
    const double inset = 4 * scale, sample = 40 * scale, gap = 5 * scale;
    const double line_height = std::max(12 * scale, legend_metrics.ascent() + legend_metrics.descent() + 1);
    const double box_width = 2 * inset + sample + gap + legend_metrics.horizontalAdvance(legend);
    const QRectF box(std::max(plot.left() + 2, plot.right() - 8 - box_width),
                     plot.top() + 4, box_width, 4 * scale + line_height);
    painter.setPen(Qt::black);
    painter.setBrush(Qt::white);
    painter.drawRect(box);
    const double sample_start = box.left() + inset;
    painter.setPen(Qt::blue);
    painter.drawLine(QLineF(sample_start, box.center().y(), sample_start + sample, box.center().y()));
    painter.setPen(Qt::black);
    painter.drawText(QRectF(sample_start + sample + gap, box.top() + 2 * scale,
                            legend_metrics.horizontalAdvance(legend), line_height),
                     Qt::AlignLeft | Qt::AlignVCenter, legend);
}

} // namespace cam::gui
