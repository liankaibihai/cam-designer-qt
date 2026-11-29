#pragma once

#include "core/types.h"
#include <QPointF>
#include <QRect>
#include <QVariantAnimation>
#include <QWidget>
#include <optional>
#include <span>
#include <vector>

namespace cam::gui {

class TrackCanvasWidget : public QWidget {
    Q_OBJECT
public:
    explicit TrackCanvasWidget(QWidget* parent = nullptr);

    void setSceneData(
        const CamProject& proj,
        const ForwardResult* fwd,
        const ReverseResult* rev,
        bool show_reverse_overlay,
        int edit_mode,
        int selected_row_1based,
        int anim_index);

    void setShowReverseOverlay(bool show);
    void setAnimationIndex(int idx);
    void setAnimationPlaying(bool playing);
    void setAiGradientStep(std::optional<double> step);
    void setCarReferenceView(bool show);
    void fitToScene();

signals:
    void carReferenceViewClosed();
    void checkpointSelected(int row_1based);
    void controlPointSelected(int row_1based);
    void controlPointDragAction(int index, double world_x, double world_y, int phase); // 0=begin, 1=move, 2=commit, 3=cancel
    void cursorWorldMoved(double world_x, double world_y, bool inside);

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void leaveEvent(QEvent* event) override;

private:
    QRect plotRect() const;
    QRectF availablePlotRect() const;
    QRectF projectBounds() const;
    std::optional<QRectF> referenceBounds() const;
    void fitBounds(const QRectF& bounds);
    void updatePlotGeometry();
    void clampViewCenter();
    void animateView(double scale, Vec2 center);
    void animateFitToScene();
    QPointF worldToScreen(const Vec2& p) const;
    Vec2 screenToWorld(const QPointF& s) const;
    void cancelControlDrag();
    int hitTestControlPoint(const QPointF& screen_pos, double radius_px = 10.0) const;
    int hitTestCheckpoint(const QPointF& screen_pos, double radius_px = 11.0) const;
    void drawGrid(QPainter& p, const QRect& pr) const;
    void drawPolyline(QPainter& p, std::span<const Vec2> pts, const QPen& pen) const;
    void drawCarSilhouette(QPainter& p, const Vec2& front, const Vec2& drive,
                          const Vec2& driven, const Vec2& sensor,
                          const Vec2& front_direction, const Vec2& body_direction) const;
    void drawLegend(QPainter& p, const QRectF& pr) const;
    void drawCheckpoints(QPainter& p) const;
    void drawCheckpointLabels(QPainter& p, const QRect& pr) const;

    CamProject project_;
    std::optional<ForwardResult> forward_;
    std::optional<ReverseResult> reverse_;
    bool show_reverse_ = false;
    int edit_mode_ = 0;
    int selected_row_1based_ = 1;
    int anim_index_ = 0;
    bool animation_playing_ = false;
    std::optional<double> ai_gradient_step_;
    bool car_reference_view_ = false;

    Vec2 view_center_{3000.0, 3000.0};
    QRectF field_bounds_{0, 0, 6000, 2000};
    QRectF available_rect_;
    QRectF plot_rect_;
    double fit_scale_ = 1.0;
    QVariantAnimation zoom_animation_;
    QVariantAnimation focus_animation_;
    double zoom_start_scale_ = 1.0;
    double zoom_target_scale_ = 1.0;
    Vec2 zoom_start_center_;
    Vec2 zoom_target_center_;
    double scale_ = 0.1;
    bool has_fitted_ = false;
    bool user_navigated_ = false;

    bool panning_ = false;
    QPointF last_pan_pos_;
    int drag_cp_index_ = -1;
    int hover_cp_index_ = -1;
};

} // namespace cam::gui
