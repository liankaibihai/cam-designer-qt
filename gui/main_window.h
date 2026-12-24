#pragma once

#include "core/app_controller.h"
#include "core/ai_optimizer.h"
#include "core/route_editing.h"

#include <QElapsedTimer>
#include <QMainWindow>
#include <QTimer>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <thread>

class QCloseEvent;
class QCheckBox;
class QComboBox;
class QEvent;
class QFrame;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTextEdit;

namespace cam::gui {

class CamProfileWidget;
class SteerPlotWidget;
class TrackCanvasWidget;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    bool openProjectFile(const std::string& path, bool interactive = true);
    bool runSmokeCheck(const std::string& path, std::string& out_summary, const std::string& screenshot_path = "");

protected:
    void closeEvent(QCloseEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void onCreateRouteFromCheckpoints();
    void onResetCalculation();
    void onOpenProject();
    void onSaveProject();
    void onExportContour();
    void onStartAi();
    void onStopAi();
    void onWaitAi();
    void onToggleAnimation();
    void onToggleReverseMode();
    void onToggleDataMode();
    void onInsertPoint();
    void onDeletePoint();
    void onUndo();
    void onFitViews();
    void onToggleCarRef();
    void onResetWeights();
    void onHelpClicked();

    void onAnimationTick();
    void onPointsTableCellChanged(int row, int col);
    void onPointsTableSelectionChanged();
    void onControlDragAction(int index, double wx, double wy, int phase);
    void onCarPartDragAction(int part, double body_x, double body_y, int phase);

private:
    enum class RouteAction { Create, Reset };
    bool rebuildRoute(RouteAction action);
    void setupUi();
    QFrame* makeTopCard(const QString& title, QWidget* body, QWidget* header_extra = nullptr);
    QLineEdit* makeFieldEdit(const std::string& field_name, bool is_vehicle_reverse_tint = false);
    void syncUiFromState();
    void populatePointsTable();
    void updateVisualsAndKpis();
    const ForwardResult* displayedCamResult() const;
    void updateReverseTints();
    void updateEditingLock();
    void updateMessagePanel(const std::string& active_field = "");
    void applyFieldEdit(const std::string& field, double raw_value, QWidget* source_widget = nullptr);
    void launchReverseWorker();
    void resetAnimation();
    void stopAnimation();
    void displayAnimationFrame();
    void setCarReferenceView(bool enabled);
    void stopBackgroundWorkers();
    void setAiStopRequests(bool after_round, bool at_local_optimum);
    void displayLatestAiRound();
    void appendLog(const std::string& msg, const char* log_state = "normal");
    void updateWindowTitle();
    bool dragInProgress() const { return drag_snapshot_.valid; }
    bool beginDragPreview();
    void finishDragPreview(bool committed);

    AppState state_;
    std::unique_ptr<ControlPointDragSession> drag_session_;
    UndoSnapshot drag_snapshot_;
    int dragged_car_part_ = 0;
    bool updating_ui_ = false;
    bool anim_playing_ = false;
    int anim_index_ = -1; // No selected frame until playback starts.
    int anim_tick_ = 0;
    bool reverse_running_ = false;
    bool reverse_pending_ = false;
    std::shared_ptr<const AppState> reverse_source_;
    std::shared_ptr<const ReverseAutoDenseResult> locked_reverse_;

    OptimizeStopRequests ai_stop_requests_;
    struct AiPreview {
        OptimizeProgress progress;
        std::optional<ForwardResult> forward;
    };
    std::mutex ai_preview_mutex_;
    std::optional<AiPreview> ai_preview_;
    std::atomic<bool> closing_{false};
    std::thread ai_thread_;
    std::thread reverse_thread_;

    QTimer* anim_timer_ = nullptr;
    QTimer* reverse_debounce_timer_ = nullptr;
    QTimer training_refresh_timer_;
    QElapsedTimer training_clock_;

    // Header
    QLabel* sim_status_label_ = nullptr;
    QSpinBox* training_threads_ = nullptr;
    QCheckBox* short_route_ = nullptr;

    // Card 1: 按钮
    QPushButton* create_btn_ = nullptr;
    QPushButton* reset_btn_ = nullptr;
    QPushButton* input_btn_ = nullptr;
    QPushButton* export_btn_ = nullptr;
    QLineEdit* file_name_edit_ = nullptr;
    QComboBox* export_format_combo_ = nullptr;
    QLineEdit* export_type_edit_ = nullptr;
    QPushButton* ai_btn_ = nullptr;
    QPushButton* stop_btn_ = nullptr;
    QPushButton* wait_btn_ = nullptr;
    QPushButton* anim_btn_ = nullptr;
    QPushButton* simulat_btn_ = nullptr;
    QPushButton* toggle_points_btn_ = nullptr;
    QPushButton* add_line_btn_ = nullptr;
    QPushButton* del_line_btn_ = nullptr;
    QLineEdit* line_num_edit_ = nullptr;

    // Card 2: 小车参数
    QPushButton* save_btn_ = nullptr;
    QPushButton* car_ref_btn_ = nullptr;
    std::unordered_map<std::string, QLineEdit*> field_edits_;
    std::vector<QWidget*> reverse_tint_widgets_;
    std::vector<QWidget*> all_input_widgets_;

    // Card 4 header button
    QPushButton* reset_weights_btn_ = nullptr;

    // Left DataPanel
    QTableWidget* data_table_ = nullptr;
    QTextEdit* message_box_ = nullptr;
    QTextEdit* log_box_ = nullptr;

    // Right PlotPanel (3 plots filling full height)
    TrackCanvasWidget* track_canvas_ = nullptr;
    SteerPlotWidget* steer_plot_ = nullptr;
    CamProfileWidget* cam_profile_ = nullptr;
};

} // namespace cam::gui
