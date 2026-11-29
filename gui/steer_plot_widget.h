#pragma once

#include "core/types.h"

#include <QPolygonF>
#include <QWidget>

namespace cam::gui {

class SteerPlotWidget : public QWidget {
    Q_OBJECT
public:
    explicit SteerPlotWidget(QWidget* parent = nullptr);

    void setPlotData(const ForwardResult* fwd, const ReverseResult* rev,
                     bool show_reverse, int anim_index);
    void setAnimationIndex(int idx);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    QPolygonF samples_; // distance (mm), steering angle (degrees)
    QPolygonF screen_points_;
    QRectF cached_plot_rect_;
    double max_arc_ = 1.0;
    double min_steer_ = -1.0;
    double max_steer_ = 1.0;
    bool showing_reverse_ = false;
    int anim_index_ = -1;
};

} // namespace cam::gui
