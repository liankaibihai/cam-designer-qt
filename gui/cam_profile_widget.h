#pragma once

#include "core/types.h"
#include <QRect>
#include <QWidget>

namespace cam::gui {

class CamProfileWidget : public QWidget {
    Q_OBJECT
public:
    explicit CamProfileWidget(QWidget* parent = nullptr);

    void setCamData(
        const CamProject& proj,
        const ForwardResult* fwd,
        int anim_index, bool reverse = false);

    void setAnimationIndex(int idx);
    void setDisplayMode(int mode); // 0 = Cam contour, 1 = CarReferencePlot
    int displayMode() const { return display_mode_; }
    void fitToProfile();

signals:
    void carPartDragAction(int part, double body_x, double body_y, int phase); // 0.1 mm quantized

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void leaveEvent(QEvent* event) override;

private:
    QRect plotRect() const;
    void updateTransform();
    void cancelDrag();
    QPointF camToScreen(const Vec2& p) const;
    Vec2 screenToCam(const QPointF& s) const;
    void paintCamMode(QPainter& p, const QRect& pr);
    void paintCarRefMode(QPainter& p, const QRect& pr);
    int hitTestCarRefPart(const QPointF& pos) const;

    CamProject project_;
    std::vector<Vec2> theoretical_, actual_;
    std::vector<int> matched_;
    std::vector<int> crossings_;
    double front_steer_ = 0.0;
    bool has_car_ = false;
    bool reverse_ = false;
    int anim_index_ = -1;
    int display_mode_ = 0; // 0 = Cam, 1 = CarReference
    Vec2 center_{0.0, 0.0};
    double scale_ = 2.0;
    QPointF view_origin_;
    double cam_extent_ = 10.0;

    int drag_part_ = 0;
    int hover_part_ = 0;
    QPointF hover_pos_;
    Vec2 grab_offset_;
};

} // namespace cam::gui
