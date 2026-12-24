#include "gui/main_window.h"

#include "core/forward_scoring.h"
#include "core/project_io.h"
#include "core/reverse_export.h"
#include "core/route_refinement.h"
#include "gui/cam_profile_widget.h"
#include "gui/camx_io.h"
#include "gui/steer_plot_widget.h"
#include "gui/track_canvas.h"
#include "gui/ui_style.h"

#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIntValidator>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMetaObject>
#include <QPixmap>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStyledItemDelegate>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextEdit>
#include <QTemporaryFile>
#include <QTextBrowser>
#include <QThread>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <sstream>

namespace cam::gui {

namespace {

QString routeChangeNote(int round, double worst_visit_mm) {
    if (round < 0) return {};
    const auto note = round == 0 ? QStringLiteral(" | 沿用起始路线") : QStringLiteral(" | 路线最近更新于第 %1 轮").arg(round);
    return note + QStringLiteral(" | 正反推最大打卡偏差 %1 mm").arg(worst_visit_mm, 0, 'f', 3);
}

bool savePrimaryCam(const CamProject& project, const std::string& path, std::string& error) {
    if (path.empty()) return false;
    std::vector<ProjectDiagnostic> diagnostics;
    std::string saved;
    return save_project_cam(project, path, diagnostics, saved, error);
}

QStringList outputDirectories(const QString& subdir) {
    QDir install(QCoreApplication::applicationDirPath());
    if (install.dirName().compare(QStringLiteral("AI Cam Designer"), Qt::CaseInsensitive) == 0)
        install.cdUp();
    QStringList dirs{install.filePath(subdir)};
    const QString documents = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
    if (!documents.isEmpty())
        dirs << QDir(documents).filePath(QStringLiteral("AI Cam Designer/") + subdir);
    const QString local = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    if (!local.isEmpty()) dirs << QDir(local).filePath(subdir);
    dirs.removeDuplicates();
    return dirs;
}

bool validFileStem(const QString& name) {
    static const QRegularExpression invalid(QStringLiteral(R"([<>:"/\\|?*\x00-\x1f])"));
    static const QRegularExpression reserved(
        QStringLiteral(R"(^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(\.|$))"),
        QRegularExpression::CaseInsensitiveOption);
    return !name.isEmpty() && !name.endsWith('.') && !invalid.match(name).hasMatch() &&
           !reserved.match(name).hasMatch();
}

bool writeExportFile(const QString& path, const QByteArray& data, QString& error) {
    QSaveFile file(path);
    if (file.open(QIODevice::WriteOnly) && file.write(data) == data.size() && file.commit()) return true;
    error = QDir::toNativeSeparators(path) + QStringLiteral(" — ") + file.errorString();
    return false;
}

// Publish the complete package under a new name. QFile::rename refuses to replace
// an existing destination even if another instance creates it while we are writing.
QString writeOutput(const QString& subdir, const QString& name, const QByteArray& data,
                    bool replace, QString& error) {
    for (const QString& directory : outputDirectories(subdir)) {
        if (!QDir().mkpath(directory)) continue;
        const QDir dir(directory);
        const QString path = dir.filePath(name);
        if (replace) {
            if (writeExportFile(path, data, error)) return path;
        } else {
            QTemporaryFile file(dir.filePath(QStringLiteral(".cam-XXXXXX")));
            if (file.open() && file.write(data) == data.size() && file.flush()) {
                file.close();
                if (file.rename(path)) {
                    file.setAutoRemove(false);
                    return path;
                }
            }
            if (QFileInfo::exists(path)) {
                error = QStringLiteral("数据包已存在，未覆盖：%1（请修改文件名后重试）").arg(path);
                return {};
            }
            error = file.errorString();
        }
    }
    if (error.isEmpty()) error = QStringLiteral("没有可写的输出目录");
    return {};
}

QString fmt_num(double v, int prec = 4) {
    if (!std::isfinite(v)) return QStringLiteral("0");
    if (std::abs(v) < 1e-12) v = 0.0;
    return QString::number(v, 'g', prec + 2);
}

// Use the same alignment and value range while editing as in the displayed table.
class PointTableDelegate final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;

    QWidget* createEditor(QWidget* parent, const QStyleOptionViewItem& option,
                          const QModelIndex& index) const override {
        QWidget* editor = QStyledItemDelegate::createEditor(parent, option, index);
        if (auto* field = qobject_cast<QLineEdit*>(editor)) {
            field->setAlignment(Qt::AlignCenter);
            if (index.column() == 4) field->setValidator(new QIntValidator(0, 10, field));
        }
        return editor;
    }

    void initStyleOption(QStyleOptionViewItem* option, const QModelIndex& index) const override {
        QStyledItemDelegate::initStyleOption(option, index);
        option->displayAlignment = Qt::AlignCenter;
    }
};


} // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    qApp->setStyleSheet(QString::fromUtf8(kUiV2StyleSheet));
    setupUi();

    anim_timer_ = new QTimer(this);
    anim_timer_->setInterval(30);
    connect(anim_timer_, &QTimer::timeout, this, &MainWindow::onAnimationTick);

    reverse_debounce_timer_ = new QTimer(this);
    reverse_debounce_timer_->setSingleShot(true);
    reverse_debounce_timer_->setInterval(300);
    connect(reverse_debounce_timer_, &QTimer::timeout, this, &MainWindow::launchReverseWorker);
    training_refresh_timer_.setInterval(200);
    connect(&training_refresh_timer_, &QTimer::timeout, this, [this] { updateMessagePanel(); });

    // Keyboard shortcuts matching original desktop workflow
    new QShortcut(QKeySequence::Open, this, SLOT(onOpenProject()));
    new QShortcut(QKeySequence::Save, this, SLOT(onSaveProject()));
    new QShortcut(QKeySequence::Undo, this, SLOT(onUndo()));
    new QShortcut(QKeySequence(Qt::Key_F), this, SLOT(onFitViews()));

    state_.baseline_project = state_.project;
    syncUiFromState();
    appendLog("等待导入数据包或创建新工程");
}

MainWindow::~MainWindow() {
    stopBackgroundWorkers();
}

void MainWindow::closeEvent(QCloseEvent* event) {
    stopBackgroundWorkers();
    QMainWindow::closeEvent(event);
}

void MainWindow::stopBackgroundWorkers() {
    closing_.store(true);
    training_refresh_timer_.stop();
    ++state_.reverse_epoch;
    if (anim_timer_) anim_timer_->stop();
    if (reverse_debounce_timer_) reverse_debounce_timer_->stop();
    if (ai_thread_.joinable()) ai_thread_.join();
    if (reverse_thread_.joinable()) reverse_thread_.join();
}

QFrame* MainWindow::makeTopCard(const QString& title, QWidget* body, QWidget* header_extra) {
    auto* card = new QFrame();
    card->setObjectName(QStringLiteral("topPanel"));
    card->setProperty("panel", QStringLiteral("true"));
    card->setProperty("group", QStringLiteral("true"));

    auto* cv = new QVBoxLayout(card);
    cv->setContentsMargins(3, 2, 3, 2);
    cv->setSpacing(2);

    auto* hl = new QHBoxLayout();
    hl->setContentsMargins(0, 0, header_extra ? 3 : 0, 0);
    hl->setSpacing(4);

    auto* tlbl = new QLabel(title, card);
    tlbl->setObjectName(QStringLiteral("topPanelTitle"));
    tlbl->setProperty("role", QStringLiteral("section"));
    tlbl->setAlignment(Qt::AlignCenter);
    tlbl->setFixedHeight(16);
    hl->addWidget(tlbl, 1, Qt::AlignCenter);
    if (header_extra) {
        hl->addWidget(header_extra, 0, Qt::AlignRight | Qt::AlignVCenter);
    }

    cv->addLayout(hl);
    cv->addWidget(body, 1);
    return card;
}

QLineEdit* MainWindow::makeFieldEdit(const std::string& field_name, bool is_vehicle_reverse_tint) {
    auto* le = new QLineEdit();
    le->setProperty("field", QStringLiteral("true"));
    le->setProperty("field_id", QString::fromStdString(field_name));
    le->setAlignment(Qt::AlignCenter);
    QFont field_font = le->font();
    field_font.setPointSize(10);
    le->setFont(field_font);
    le->setFixedHeight(18);
    le->setMinimumWidth(36);
    le->installEventFilter(this);

    field_edits_[field_name] = le;
    all_input_widgets_.push_back(le);
    if (is_vehicle_reverse_tint) {
        reverse_tint_widgets_.push_back(le);
    }

    connect(le, &QLineEdit::editingFinished, this, [this, le, field_name]() {
        if (updating_ui_) return;
        bool ok = false;
        double v = le->text().trimmed().toDouble(&ok);
        if (!ok) {
            le->setProperty("state", QStringLiteral("warning"));
            repolish_widget(le);
            appendLog(field_name + ": 输入数字格式无效，已恢复原值", "warning");
            syncUiFromState();
            return;
        }
        applyFieldEdit(field_name, v, le);
    });
    return le;
}

void MainWindow::setupUi() {
    qApp->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 9));
    auto* root = new QWidget(this);
    root->setObjectName(QStringLiteral("root"));
    root->setAttribute(Qt::WA_StyledBackground);
    auto* root_layout = new QVBoxLayout(root);
    root_layout->setContentsMargins(5, 5, 5, 5);
    root_layout->setSpacing(5);

    // =========================================================================
    // Header
    // =========================================================================
    auto* header = new QFrame(root);
    header->setObjectName(QStringLiteral("header"));
    header->setFixedHeight(28);
    auto* hlay = new QHBoxLayout(header);
    hlay->setContentsMargins(4, 1, 4, 1);
    hlay->addSpacing(210);

    auto* app_title = new QLabel(QStringLiteral("工程训练大赛    开环打卡赛题    AI凸轮设计APP"), header);
    app_title->setProperty("role", QStringLiteral("appTitle"));
    app_title->setAlignment(Qt::AlignCenter);
    hlay->addWidget(app_title, 1);

    sim_status_label_ = new QLabel(header);
    sim_status_label_->setObjectName(QStringLiteral("simulationStatus"));
    sim_status_label_->setProperty("role", QStringLiteral("status"));
    sim_status_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    sim_status_label_->hide();
    hlay->addWidget(sim_status_label_);

    auto* ver_lbl = new QLabel(QStringLiteral("3.2.2"), header);
    ver_lbl->setProperty("role", QStringLiteral("appVersion"));
    ver_lbl->setFixedWidth(120);
    ver_lbl->setAlignment(Qt::AlignCenter);
    hlay->addWidget(ver_lbl);

    auto* help_btn = new QPushButton(QStringLiteral("帮助"), header);
    help_btn->setProperty("button", QStringLiteral("true"));
    help_btn->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
    help_btn->setFixedSize(90, 22);
    connect(help_btn, &QPushButton::clicked, this, &MainWindow::onHelpClicked);
    hlay->addWidget(help_btn);

    root_layout->addWidget(header);

    // =========================================================================
    // Band 2: TopPanels (#topPanels, 4 flat cards with stretch 3:6:3:4)
    // =========================================================================
    auto* top_panels = new QWidget(root);
    top_panels->setObjectName(QStringLiteral("topPanels"));
    top_panels->setFixedHeight(150);
    auto* tlay = new QHBoxLayout(top_panels);
    tlay->setContentsMargins(0, 0, 0, 0);
    tlay->setSpacing(5);

    // --- Card 1: 按钮 (stretch 3, 5x3 grid matching FUN_140022260) ---
    {
        auto* body = new QWidget();
        auto* gl = new QGridLayout(body);
        gl->setContentsMargins(3, 0, 3, 4);
        gl->setHorizontalSpacing(4);
        gl->setVerticalSpacing(2);
        for (int c = 0; c < 3; ++c) gl->setColumnStretch(c, 1);

        auto mk_btn = [&](const QString& txt, const char* obj, bool primary = false) {
            auto* b = new QPushButton(txt, body);
            b->setProperty("button", QStringLiteral("true"));
            if (primary) b->setProperty("primary", QStringLiteral("true"));
            if (obj) b->setObjectName(QLatin1String(obj));
            QFont bf = b->font();
            bf.setPointSize(10);
            bf.setBold(true);
            b->setFont(bf);
            b->setFixedHeight(22);
            return b;
        };

        create_btn_ = mk_btn(QStringLiteral("创建"), "Create_Button", true);
        reset_btn_ = mk_btn(QStringLiteral("重置"), "Reset_Button");
        reset_btn_->setToolTip(QStringLiteral("按当前打卡点重建控制点，清零梯度和训练进度。保留参数，不写入文件。可用 Ctrl+Z 撤销。"));
        input_btn_ = mk_btn(QStringLiteral("导入"), "Input_Button");
        export_btn_ = mk_btn(QStringLiteral("导出"), "Export_Button");

        file_name_edit_ = new QLineEdit(QStringLiteral("凸轮设计"), body);
        file_name_edit_->setObjectName(QStringLiteral("fileName"));
        file_name_edit_->setProperty("field", QStringLiteral("true"));
        file_name_edit_->setProperty("field_id", QStringLiteral("file_name"));
        file_name_edit_->installEventFilter(this);
        file_name_edit_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        file_name_edit_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
        file_name_edit_->setFixedHeight(18);
        file_name_edit_->setMinimumWidth(36);
        file_name_edit_->setToolTip(QStringLiteral("输出文件名前缀（不含扩展名）"));

        export_format_combo_ = new QComboBox(body);
        export_format_combo_->setObjectName(QStringLiteral("fileFormat"));
        export_format_combo_->setProperty("field", QStringLiteral("true"));
        export_format_combo_->setProperty("field_id", QStringLiteral("file_format"));
        export_format_combo_->installEventFilter(this);
        export_format_combo_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
        export_format_combo_->setFixedHeight(18);
        export_format_combo_->addItem(QStringLiteral("txt.sw"), QStringLiteral("txt_sw"));
        export_format_combo_->addItem(QStringLiteral("scr.spline"), QStringLiteral("scr_spline"));
        export_format_combo_->addItem(QStringLiteral("scr.line"), QStringLiteral("scr_line"));
        export_format_combo_->addItem(QStringLiteral("scr.arc"), QStringLiteral("scr_arc"));
        export_format_combo_->addItem(QStringLiteral("ibl"), QStringLiteral("ibl"));
        export_format_combo_->addItem(QStringLiteral("dat"), QStringLiteral("dat"));
        export_format_combo_->addItem(QStringLiteral("txt.high"), QStringLiteral("txt_high"));
        export_format_combo_->addItem(QStringLiteral("xls"), QStringLiteral("xls"));

        export_type_edit_ = new QLineEdit(QStringLiteral("10"), body);
        export_type_edit_->setObjectName(QStringLiteral("exportType"));
        export_type_edit_->setProperty("field", QStringLiteral("true"));
        export_type_edit_->setProperty("field_id", QStringLiteral("export_type"));
        export_type_edit_->installEventFilter(this);
        export_type_edit_->setAlignment(Qt::AlignCenter);
        export_type_edit_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
        export_type_edit_->setFixedHeight(18);
        export_type_edit_->setMinimumWidth(36);
        export_type_edit_->setValidator(new QIntValidator(1, 10, export_type_edit_));
        export_type_edit_->setToolTip(QStringLiteral("导出曲线类型 (1..10)：\n1 打卡点 | 2 控制点 | 3 前轮 | 4 车身 | 5 主动轮\n6 从动轮 | 7 传感器 | 8 前轮转角 | 9 理论凸轮 | 10 实际凸轮"));
        all_input_widgets_.push_back(export_type_edit_);
        connect(export_type_edit_, &QLineEdit::editingFinished, this, [this]() {
            if (updating_ui_) return;
            bool ok = false;
            int v = export_type_edit_->text().trimmed().toInt(&ok);
            if (!ok) { syncUiFromState(); return; }
            applyFieldEdit("export_type", static_cast<double>(std::clamp(v, 1, 10)), export_type_edit_);
        });

        ai_btn_ = mk_btn(QStringLiteral("AI设计"), "AI_Button");
        stop_btn_ = mk_btn(QStringLiteral("停止"), "Stop_Button");
        stop_btn_->setToolTip(QStringLiteral("保留已验收路线后停止训练"));
        wait_btn_ = mk_btn(QStringLiteral("等待"), "Wait_Button");
        wait_btn_->setToolTip(QStringLiteral("下一次局部最优时停止"));

        anim_btn_ = mk_btn(QStringLiteral("动画"), "Animation_Button");
        simulat_btn_ = mk_btn(QStringLiteral("正向计算"), "Simulat_Button");
        simulat_btn_->setToolTip(QStringLiteral("点击切换 正向计算 / 反推仿真 模式"));
        toggle_points_btn_ = mk_btn(QStringLiteral("切换数据"), "TogglePoints_Button");

        add_line_btn_ = mk_btn(QStringLiteral("添加行"), "AddLine_Button");
        del_line_btn_ = mk_btn(QStringLiteral("删除行"), "DeleteLine_Button");
        line_num_edit_ = new QLineEdit(QStringLiteral("1"), body);
        line_num_edit_->setObjectName(QStringLiteral("lineNum"));
        line_num_edit_->setProperty("field", QStringLiteral("true"));
        line_num_edit_->setProperty("field_id", QStringLiteral("line_num"));
        line_num_edit_->installEventFilter(this);
        line_num_edit_->setAlignment(Qt::AlignCenter);
        line_num_edit_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
        line_num_edit_->setFixedHeight(18);
        line_num_edit_->setMinimumWidth(36);
        line_num_edit_->setValidator(new QIntValidator(1, 1000000, line_num_edit_));
        line_num_edit_->setToolTip(QStringLiteral("添加行/删除行的目标行号（1 起）"));

        gl->addWidget(create_btn_, 0, 0);
        gl->addWidget(input_btn_, 0, 1);
        gl->addWidget(export_btn_, 0, 2);
        gl->addWidget(file_name_edit_, 1, 0);
        gl->addWidget(export_format_combo_, 1, 1);
        gl->addWidget(export_type_edit_, 1, 2);
        gl->addWidget(ai_btn_, 2, 0);
        gl->addWidget(stop_btn_, 2, 1);
        gl->addWidget(wait_btn_, 2, 2);
        gl->addWidget(anim_btn_, 3, 0);
        gl->addWidget(simulat_btn_, 3, 1);
        gl->addWidget(toggle_points_btn_, 3, 2);
        gl->addWidget(add_line_btn_, 4, 0);
        gl->addWidget(del_line_btn_, 4, 1);
        gl->addWidget(line_num_edit_, 4, 2, Qt::AlignVCenter);

        connect(create_btn_, &QPushButton::clicked, this, &MainWindow::onCreateRouteFromCheckpoints);
        connect(reset_btn_, &QPushButton::clicked, this, &MainWindow::onResetCalculation);
        connect(input_btn_, &QPushButton::clicked, this, &MainWindow::onOpenProject);
        connect(export_btn_, &QPushButton::clicked, this, &MainWindow::onExportContour);
        connect(ai_btn_, &QPushButton::clicked, this, &MainWindow::onStartAi);
        connect(stop_btn_, &QPushButton::clicked, this, &MainWindow::onStopAi);
        connect(wait_btn_, &QPushButton::clicked, this, &MainWindow::onWaitAi);
        connect(anim_btn_, &QPushButton::clicked, this, &MainWindow::onToggleAnimation);
        connect(simulat_btn_, &QPushButton::clicked, this, &MainWindow::onToggleReverseMode);
        connect(toggle_points_btn_, &QPushButton::clicked, this, &MainWindow::onToggleDataMode);
        connect(add_line_btn_, &QPushButton::clicked, this, &MainWindow::onInsertPoint);
        connect(del_line_btn_, &QPushButton::clicked, this, &MainWindow::onDeletePoint);

        tlay->addWidget(makeTopCard(QStringLiteral("按钮"), body, reset_btn_), 3);
    }

    // --- Card 2: 小车参数 (stretch 6, exact 6x6 vertical-left + horizontal-right) ---
    {
        auto* body = new QWidget();
        auto* gl = new QGridLayout(body);
        gl->setContentsMargins(3, 0, 3, 4);
        gl->setHorizontalSpacing(6);
        gl->setVerticalSpacing(2);
        for (int c = 0; c < 6; ++c) {
            gl->setColumnMinimumWidth(c, 72);
            gl->setColumnStretch(c, 1);
        }

        auto mk_field_lbl = [&](const QString& txt) {
            auto* lb = new QLabel(txt, body);
            lb->setProperty("role", QStringLiteral("field"));
            lb->setAlignment(Qt::AlignCenter);
            lb->setFixedHeight(18);
            return lb;
        };
        auto add_vfield = [&](int top_row, int col, const QString& txt, QWidget* w) {
            gl->addWidget(mk_field_lbl(txt), top_row, col);
            gl->addWidget(w, top_row + 1, col);
        };
        auto add_hpair = [&](int row, const QString& txt, const std::string& f1, const std::string& f2, bool rev) {
            gl->addWidget(mk_field_lbl(txt), row, 3);
            gl->addWidget(makeFieldEdit(f1, rev), row, 4);
            gl->addWidget(makeFieldEdit(f2, rev), row, 5);
        };

        save_btn_ = new QPushButton(QStringLiteral("保存"), body);
        save_btn_->setObjectName(QStringLiteral("Save_Button"));
        save_btn_->setProperty("button", QStringLiteral("true"));
        save_btn_->setFixedHeight(19);
        connect(save_btn_, &QPushButton::clicked, this, &MainWindow::onSaveProject);

        car_ref_btn_ = new QPushButton(QStringLiteral("小车参考图"), body);
        car_ref_btn_->setObjectName(QStringLiteral("CarRef_Button"));
        car_ref_btn_->setProperty("button", QStringLiteral("true"));
        car_ref_btn_->setCheckable(true);
        car_ref_btn_->setFixedHeight(19);
        connect(car_ref_btn_, &QPushButton::clicked, this, &MainWindow::onToggleCarRef);

        auto* car_type_edit = makeFieldEdit("car_type", true);
        car_type_edit->setObjectName(QStringLiteral("carType"));
        car_type_edit->setValidator(new QIntValidator(1, 5, car_type_edit));
        car_type_edit->setToolTip(QStringLiteral("小车机构类型 (1..5)"));

        // Left half (cols 0..2): 3x3 vertical stacked fields matching FUN_140022260
        add_vfield(0, 0, QStringLiteral("工程"), save_btn_);
        add_vfield(0, 1, QStringLiteral("视图"), car_ref_btn_);
        add_vfield(0, 2, QStringLiteral("小车类型"), car_type_edit);
        add_vfield(2, 0, QStringLiteral("主动轮直径"), makeFieldEdit("dh", true));
        add_vfield(2, 1, QStringLiteral("总传动比"), makeFieldEdit("i_total", true));
        add_vfield(2, 2, QStringLiteral("转向偏距"), makeFieldEdit("c", true));
        add_vfield(4, 0, QStringLiteral("推杆半径"), makeFieldEdit("r", true));
        add_vfield(4, 1, QStringLiteral("基圆直径"), makeFieldEdit("d", true));
        add_vfield(4, 2, QStringLiteral("凸轮厚度"), makeFieldEdit("f", true));

        // Right half (cols 3..5): exact 6 horizontal rows matching FUN_1400167b0
        add_hpair(0, QStringLiteral("场地X轴"), "xmin", "xmax", false);
        add_hpair(1, QStringLiteral("场地Y轴"), "ymin", "ymax", false);
        add_hpair(2, QStringLiteral("主动轮坐标"), "driving_x", "driving_y", true);
        add_hpair(3, QStringLiteral("从动轮坐标"), "driven_x", "driven_y", true);
        add_hpair(4, QStringLiteral("传感器坐标"), "sensor_x", "sensor_y", true);
        gl->addWidget(mk_field_lbl(QStringLiteral("发车角度")), 5, 3);
        gl->addWidget(makeFieldEdit("vc_angle", false), 5, 4, 1, 2);

        tlay->addWidget(makeTopCard(QStringLiteral("小车参数"), body), 6);
    }

    // --- Card 3: 训练参数 (stretch 3, exact 6x3 vertical stacked grid) ---
    {
        auto* body = new QWidget();
        auto* gl = new QGridLayout(body);
        gl->setContentsMargins(3, 0, 3, 4);
        gl->setHorizontalSpacing(6);
        gl->setVerticalSpacing(2);
        for (int c = 0; c < 3; ++c) gl->setColumnStretch(c, 1);

        auto add_vparam = [&](int top_row, int col, const QString& lbl, const std::string& fid) {
            auto* lb = new QLabel(lbl, body);
            lb->setProperty("role", QStringLiteral("field"));
            lb->setAlignment(Qt::AlignCenter);
            lb->setFixedHeight(18);
            gl->addWidget(lb, top_row, col);
            gl->addWidget(makeFieldEdit(fid), top_row + 1, col);
        };

        add_vparam(0, 0, QStringLiteral("训练轮数"), "train_times");
        add_vparam(0, 1, QStringLiteral("控制点数量"), "control_points_num");
        add_vparam(0, 2, QStringLiteral("每段采样点数"), "segments_num");
        add_vparam(2, 0, QStringLiteral("贝塞尔阶数"), "bezier_index");
        add_vparam(2, 1, QStringLiteral("方向搜索步长"), "gradient_force");
        add_vparam(2, 2, QStringLiteral("方向修正比例"), "study_rate");
        add_vparam(4, 0, QStringLiteral("平滑强度"), "smooth_rate");
        add_vparam(4, 1, QStringLiteral("评分扰动间隔"), "disturb_gap");
        add_vparam(4, 2, QStringLiteral("评分扰动幅度"), "disturb_index");

        training_threads_ = new QSpinBox();
        training_threads_->setObjectName(QStringLiteral("trainingThreads"));
        training_threads_->setAccessibleName(QStringLiteral("训练线程数"));
        training_threads_->setRange(0, std::max(1, QThread::idealThreadCount()));
        training_threads_->setSpecialValueText(QStringLiteral("自动线程"));
        training_threads_->setSuffix(QStringLiteral(" 线程"));
        training_threads_->setToolTip(QStringLiteral("自动模式在训练中比较候选计算耗时，选择线程数。也可指定固定线程数。"));
        all_input_widgets_.push_back(training_threads_);
        auto* settings = new QWidget(body);
        auto* row = new QHBoxLayout(settings);
        row->setContentsMargins(0, 0, 0, 0);
        short_route_ = new QCheckBox(QStringLiteral("打卡优先"), settings);
        short_route_->setObjectName(QStringLiteral("preferShortRoute"));
        short_route_->setChecked(true);
        short_route_->setToolTip(QStringLiteral("两种模式都按顺序计算打卡距离。勾选后优先减少正反推打卡偏差，取消勾选后按原版综合评分选路线。"));
        all_input_widgets_.push_back(short_route_);
        row->addWidget(short_route_);
        row->addWidget(training_threads_);
        tlay->addWidget(makeTopCard(QStringLiteral("训练参数"), body, settings), 3);
    }

    // --- Card 4: AI 权重（1–10，越大越优先） (stretch 4, 6x5 grid matching FUN_140022260) ---
    {
        reset_weights_btn_ = new QPushButton(QStringLiteral("默认"));
        reset_weights_btn_->setObjectName(QStringLiteral("Reset_Weights_Button"));
        reset_weights_btn_->setProperty("button", QStringLiteral("true"));
        reset_weights_btn_->setMinimumWidth(std::max(96, reset_weights_btn_->fontMetrics().horizontalAdvance(reset_weights_btn_->text()) + 36));
        reset_weights_btn_->setFixedHeight(22);
        connect(reset_weights_btn_, &QPushButton::clicked, this, &MainWindow::onResetWeights);

        auto* body = new QWidget();
        auto* gl = new QGridLayout(body);
        gl->setContentsMargins(3, 0, 3, 3);
        gl->setHorizontalSpacing(6);
        gl->setVerticalSpacing(1);

        static const char* kFullWeightLabels[12] = {
            "控制点距离平方的和",
            "转角曲线大小",
            "转角曲线变化",
            "转角曲线变速",
            "转角曲线变加速",
            "凸轮推程变化率",
            "凸轮推程加速度",
            "理论凸轮弯曲程度",
            "实际凸轮轮廓长度",
            "实际凸轮交叉点",
            "实际凸轮转角",
            "凸轮压力角综合量"
        };

        const QFontMetrics fm(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
        int max_lbl_w = 0;
        for (int i = 0; i < 12; ++i) {
            max_lbl_w = std::max(max_lbl_w, fm.horizontalAdvance(QString::fromUtf8(kFullWeightLabels[i])));
        }
        max_lbl_w += 16;

        for (int i = 0; i < 12; ++i) {
            const int grp = i / 6;
            const int r = i % 6;
            const int col = grp * 3;
            auto* lb = new QLabel(QString::fromUtf8(kFullWeightLabels[i]), body);
            lb->setProperty("role", QStringLiteral("field"));
            lb->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
            lb->setFixedWidth(max_lbl_w);
            lb->setFixedHeight(18);
            auto* we = makeFieldEdit("index" + std::to_string(i + 1));
            we->setMinimumWidth(72);
            we->setMaximumWidth(112);
            we->setValidator(new QIntValidator(1, 10, we));
            gl->addWidget(lb, r, col);
            gl->addWidget(we, r, col + 1);
        }
        gl->setColumnMinimumWidth(1, 72);
        gl->setColumnMinimumWidth(2, 18);
        gl->setColumnMinimumWidth(4, 72);
        gl->setColumnStretch(1, 1);
        gl->setColumnStretch(4, 1);

        tlay->addWidget(makeTopCard(QStringLiteral("AI 权重（1–10，越大越优先）"), body, reset_weights_btn_), 4);
    }

    root_layout->addWidget(top_panels);

    // =========================================================================
    // Band 3: Bottom Main Area (Left #dataPanel 336px + Right PlotPanel 3 plots)
    // =========================================================================
    auto* bottom_row = new QWidget(root);
    auto* blay = new QHBoxLayout(bottom_row);
    blay->setContentsMargins(0, 0, 0, 0);
    blay->setSpacing(5);

    // --- Left #dataPanel (stretch 3:3:1 matching FUN_1400365d0) ---
    auto* data_panel = new QWidget(bottom_row);
    data_panel->setObjectName(QStringLiteral("dataPanel"));
    data_panel->setFixedWidth(336);
    auto* dlay = new QVBoxLayout(data_panel);
    dlay->setContentsMargins(0, 0, 0, 0);
    dlay->setSpacing(5);

    data_table_ = new QTableWidget(data_panel);
    data_table_->setObjectName(QStringLiteral("dataTable"));
    data_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    data_table_->setSelectionMode(QAbstractItemView::SingleSelection);
    data_table_->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed
                                 | QAbstractItemView::AnyKeyPressed);
    data_table_->setAlternatingRowColors(false);
    data_table_->setItemDelegate(new PointTableDelegate(data_table_));
    data_table_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 8));
    data_table_->verticalHeader()->setVisible(false);
    data_table_->verticalHeader()->setDefaultSectionSize(std::max(22, data_table_->fontMetrics().height() + 6));
    data_table_->horizontalHeader()->setDefaultAlignment(Qt::AlignCenter);
    data_table_->horizontalHeader()->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 9));
    data_table_->horizontalHeader()->setFixedHeight(std::max(24, data_table_->horizontalHeader()->fontMetrics().height() + 6));
    data_table_->horizontalHeader()->setStretchLastSection(false);
    dlay->addWidget(data_table_, 3);

    message_box_ = new QTextEdit(data_panel);
    message_box_->setObjectName(QStringLiteral("logBox"));
    message_box_->setProperty("role", QStringLiteral("message"));
    message_box_->setProperty("state", QStringLiteral("normal"));
    message_box_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
    message_box_->setReadOnly(true);
    dlay->addWidget(message_box_, 3);

    log_box_ = new QTextEdit(data_panel);
    log_box_->setObjectName(QStringLiteral("authBox"));
    log_box_->setProperty("role", QStringLiteral("log"));
    log_box_->setProperty("state", QStringLiteral("normal"));
    log_box_->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
    log_box_->setReadOnly(true);
    log_box_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    log_box_->setFixedHeight(112);
    dlay->addWidget(log_box_, 1);

    connect(data_table_, &QTableWidget::cellChanged, this, &MainWindow::onPointsTableCellChanged);
    connect(data_table_, &QTableWidget::itemSelectionChanged, this, &MainWindow::onPointsTableSelectionChanged);

    blay->addWidget(data_panel);

    // --- Right PlotPanel (3-plot Grid: AreaPlot left, SteerPlot top-right, Cam/CarPlot bottom-right) ---
    auto* plot_panel = new QWidget(bottom_row);
    auto* pgrid = new QGridLayout(plot_panel);
    pgrid->setContentsMargins(0, 0, 0, 0);
    pgrid->setSpacing(5);

    track_canvas_ = new TrackCanvasWidget(plot_panel);
    steer_plot_ = new SteerPlotWidget(plot_panel);
    cam_profile_ = new CamProfileWidget(plot_panel);

    pgrid->addWidget(track_canvas_, 0, 0, 2, 1);
    pgrid->addWidget(steer_plot_,   0, 1, 1, 1);
    pgrid->addWidget(cam_profile_,  1, 1, 1, 1);
    pgrid->setColumnStretch(0, 6);
    pgrid->setColumnStretch(1, 5);
    pgrid->setRowStretch(0, 1);
    pgrid->setRowStretch(1, 3);

    blay->addWidget(plot_panel, 1);
    root_layout->addWidget(bottom_row, 1);

    setCentralWidget(root);
    resize(1820, 980);

    connect(track_canvas_, &TrackCanvasWidget::checkpointSelected, this, [this](int row) {
        state_.edit_mode = 0;
        state_.selected_row_1based = row;
        syncUiFromState();
    });
    connect(track_canvas_, &TrackCanvasWidget::controlPointSelected, this, [this](int row) {
        state_.edit_mode = 1;
        state_.selected_row_1based = row;
        syncUiFromState();
    });
    connect(track_canvas_, &TrackCanvasWidget::controlPointDragAction, this, &MainWindow::onControlDragAction);
    connect(track_canvas_, &TrackCanvasWidget::carReferenceViewClosed, this, [this]() { setCarReferenceView(false); });
    connect(cam_profile_, &CamProfileWidget::carPartDragAction, this, &MainWindow::onCarPartDragAction);
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (event->type() == QEvent::FocusIn) {
        if (auto* w = qobject_cast<QWidget*>(watched)) {
            const QString fid = w->property("field_id").toString();
            if (!fid.isEmpty()) {
                const std::string key = fid.toStdString();
                updateMessagePanel(key);
                setCarReferenceView(key == "driving_x" || key == "driving_y" ||
                    key == "driven_x" || key == "driven_y" ||
                    key == "sensor_x" || key == "sensor_y" || key == "dh" || key == "vc_angle");
            }
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::applyFieldEdit(const std::string& field, double raw_value, QWidget* source_widget) {
    if (anim_playing_ || dragInProgress()) {
        appendLog("字段未提交：动画或拖动正在进行", "warning");
        syncUiFromState();
        return;
    }
    std::string msg;
    const auto action = route_parameter_edit(
        state_, field, raw_value, &msg,
        [this](AppState&) { reverse_debounce_timer_->start(); });
    if (source_widget && field != "export_type") {
        source_widget->setProperty("state", msg.empty() ? QString() : QStringLiteral("warning"));
        repolish_widget(source_widget);
    }
    if (!msg.empty()) {
        appendLog(field + ": " + msg, "warning");
    }
    if (action == ParamRouteAction::BlockedAiRunning) {
        syncUiFromState();
        return;
    }
    if (action == ParamRouteAction::UpdatedViewOnly) {
        track_canvas_->fitToScene();
    }
    if (action == ParamRouteAction::RecalculatedForward) resetAnimation();
    syncUiFromState();
}

void MainWindow::updateReverseTints() {
    const bool rev = (state_.view_mode == 1);
    simulat_btn_->setText(rev ? QStringLiteral("反推仿真") : QStringLiteral("正向计算"));
    simulat_btn_->setProperty("state", rev ? QStringLiteral("reverse") : QString());
    repolish_widget(simulat_btn_);

    for (QWidget* w : reverse_tint_widgets_) {
        w->setProperty("state", rev ? QStringLiteral("reverse") : QString());
        repolish_widget(w);
    }

    if (auto it = field_edits_.find("control_points_num"); it != field_edits_.end()) {
        it->second->setProperty(
            "state",
            (state_.project.control_points_num > 100) ? QStringLiteral("warning") : QString());
        repolish_widget(it->second);
    }
}

void MainWindow::updateEditingLock() {
    const bool editable = !anim_playing_ && !state_.ai_running;
    reset_btn_->setEnabled(editable && state_.view_mode == 0);
    for (auto* input : all_input_widgets_) input->setEnabled(editable);
    file_name_edit_->setEnabled(editable);
    export_format_combo_->setEnabled(editable);
    line_num_edit_->setEnabled(editable);
    for (auto* button : {create_btn_, input_btn_, export_btn_, save_btn_, reset_weights_btn_,
                         toggle_points_btn_, add_line_btn_, del_line_btn_, car_ref_btn_, simulat_btn_}) {
        button->setEnabled(editable);
    }
    data_table_->setEditTriggers(editable
        ? QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed
        : QAbstractItemView::NoEditTriggers);
    anim_btn_->setEnabled(!state_.ai_running);
    ai_btn_->setEnabled(!anim_playing_);
}

void MainWindow::syncUiFromState() {
    updating_ui_ = true;
    const auto& pr = state_.project;

    auto set_d = [&](const char* k, double v) {
        if (auto it = field_edits_.find(k); it != field_edits_.end()) {
            it->second->setText(fmt_num(v, 5));
        }
    };
    auto set_i = [&](const char* k, int v) {
        if (auto it = field_edits_.find(k); it != field_edits_.end()) {
            it->second->setText(QString::number(v));
        }
    };

    set_i("car_type", pr.car_type);
    set_d("dh", pr.dh);
    set_d("i_total", pr.i_total);
    set_d("c", pr.c);
    set_d("r", pr.r);
    set_d("d", pr.d);
    set_d("f", pr.f);
    set_d("vc_angle", pr.vc_angle);
    set_d("xmin", pr.xmin);
    set_d("xmax", pr.xmax);
    set_d("ymin", pr.ymin);
    set_d("ymax", pr.ymax);
    set_d("driving_x", pr.driving_x);
    set_d("driving_y", pr.driving_y);
    set_d("driven_x", pr.driven_x);
    set_d("driven_y", pr.driven_y);
    set_d("sensor_x", pr.sensor_x);
    set_d("sensor_y", pr.sensor_y);

    set_i("train_times", pr.train_times);
    set_i("control_points_num", pr.control_points_num);
    set_i("segments_num", pr.segments_num);
    set_i("bezier_index", pr.bezier_index);
    set_d("gradient_force", pr.gradient_force);
    set_d("study_rate", pr.study_rate);
    set_d("smooth_rate", pr.smooth_rate);
    set_d("disturb_gap", pr.disturb_gap);
    set_d("disturb_index", pr.disturb_index);

    for (int i = 0; i < 12; ++i) {
        set_d(("index" + std::to_string(i + 1)).c_str(), pr.index_weights[static_cast<size_t>(i)]);
    }

    if (export_type_edit_) {
        export_type_edit_->setText(QString::number(pr.export_type));
    }
    if (line_num_edit_) {
        line_num_edit_->setText(QString::number(std::max(1, state_.selected_row_1based)));
    }
    if (car_ref_btn_ && cam_profile_) {
        const QSignalBlocker b(car_ref_btn_);
        car_ref_btn_->setChecked(cam_profile_->displayMode() == 1);
    }

    toggle_points_btn_->setText(QStringLiteral("切换数据"));
    updateEditingLock();
    updateReverseTints();
    populatePointsTable();
    updating_ui_ = false;
    updateVisualsAndKpis();
    updateWindowTitle();
}

void MainWindow::populatePointsTable() {
    const QSignalBlocker blocker(data_table_);
    data_table_->clear();
    auto* header = data_table_->horizontalHeader();
    const QFontMetrics metrics(header->font());
    header->setSectionResizeMode(QHeaderView::Fixed);
    if (state_.edit_mode == 0) {
        data_table_->setColumnCount(5);
        data_table_->setHorizontalHeaderLabels(
            {QStringLiteral("序号"), QStringLiteral("X"), QStringLiteral("Y"),
             QStringLiteral("名称"), QStringLiteral("权重")});
        const int coordinate_width = std::max(66, metrics.horizontalAdvance(QStringLiteral("-99999.99")) + 16);
        header->resizeSection(0, std::max(40, metrics.horizontalAdvance(QStringLiteral("序号")) + 16));
        header->resizeSection(1, coordinate_width);
        header->resizeSection(2, coordinate_width);
        header->setSectionResizeMode(3, QHeaderView::Stretch);
        header->resizeSection(4, std::max(44, metrics.horizontalAdvance(QStringLiteral("权重")) + 16));
        const auto& cps = state_.project.checkpoints;
        data_table_->setRowCount(static_cast<int>(cps.size()));
        for (int i = 0; i < static_cast<int>(cps.size()); ++i) {
            const auto& cp = cps[static_cast<size_t>(i)];
            const bool active = cp.enabled && cp.weight > 0;
            const QColor row_bg = active ? QColor(0xD9, 0xFF, 0xD9) : QColor(Qt::white);
            auto* idx_item = new QTableWidgetItem(QString::number(i + 1));
            idx_item->setFlags(idx_item->flags() & ~Qt::ItemIsEditable);
            idx_item->setTextAlignment(Qt::AlignCenter);
            data_table_->setItem(i, 0, idx_item);
            data_table_->setItem(i, 1, new QTableWidgetItem(QString::number(cp.x, 'g', 12)));
            data_table_->setItem(i, 2, new QTableWidgetItem(QString::number(cp.y, 'g', 12)));
            data_table_->setItem(i, 3, new QTableWidgetItem(QString::fromStdString(cp.name)));
            data_table_->setItem(i, 4, new QTableWidgetItem(QString::number(active ? cp.weight : 0)));
            for (int c = 0; c < 5; ++c) {
                if (auto* it = data_table_->item(i, c)) {
                    it->setBackground(QBrush(row_bg));
                }
            }
        }
    } else {
        data_table_->setColumnCount(3);
        data_table_->setHorizontalHeaderLabels(
            {QStringLiteral("控制点"), QStringLiteral("X"), QStringLiteral("Y")});
        header->resizeSection(0, std::max(52, metrics.horizontalAdvance(QStringLiteral("控制点")) + 16));
        header->setSectionResizeMode(1, QHeaderView::Stretch);
        header->setSectionResizeMode(2, QHeaderView::Stretch);
        const auto& pts = state_.project.control_points;
        data_table_->setRowCount(static_cast<int>(pts.size()));
        for (int i = 0; i < static_cast<int>(pts.size()); ++i) {
            const auto& pt = pts[static_cast<size_t>(i)];
            auto* idx_item = new QTableWidgetItem(QString::number(i + 1));
            idx_item->setFlags(idx_item->flags() & ~Qt::ItemIsEditable);
            idx_item->setTextAlignment(Qt::AlignCenter);
            data_table_->setItem(i, 0, idx_item);
            data_table_->setItem(i, 1, new QTableWidgetItem(QString::number(pt.x, 'g', 12)));
            data_table_->setItem(i, 2, new QTableWidgetItem(QString::number(pt.y, 'g', 12)));
        }
    }

    const int target_row = std::clamp(state_.selected_row_1based - 1, 0, std::max(0, data_table_->rowCount() - 1));
    if (data_table_->rowCount() > 0) {
        data_table_->selectRow(target_row);
    }
}

void MainWindow::updateMessagePanel(const std::string& active_field) {
    std::ostringstream oss;
    if (!active_field.empty()) {
        const auto& hm = fieldHelpMap();
        if (auto it = hm.find(active_field); it != hm.end()) {
            oss << "【字段说明：" << active_field << "】\n" << it->second << "\n\n";
        }
    }

    const auto* cam = displayedCamResult();
    const auto elapsed_ms = state_.ai_running ? training_clock_.elapsed() : state_.training.elapsed_ms;
    oss << "【当前工程指标】\n"
        << "· 训练时长：" << QString::number(elapsed_ms / 1000.0, 'f', 3).toStdString() << " sec\n"
        << "· 凸轮最大压力角：";
    if (cam && std::isfinite(cam->max_pressure_angle_deg))
        oss << QString::number(cam->max_pressure_angle_deg, 'g', 10).toStdString() << "°\n";
    else
        oss << "—\n";

    const auto* fwd_ptr = state_.forward_result.has_value() ? &(*state_.forward_result) : nullptr;
    if (fwd_ptr && !fwd_ptr->front_route.empty()) {
        const double arc = fwd_ptr->cum_driving_arc_mm.empty() ? 0.0 : fwd_ptr->cum_driving_arc_mm.back();
        oss << "· 主动轮总弧长：" << QString::number(arc, 'f', 2).toStdString() << " mm\n"
            << "· 路线所需主动轮圈数：" << QString::number(fwd_ptr->i_needed, 'f', 3).toStdString() << " 圈\n"
            << "· 工程总传动比：" << QString::number(state_.project.i_total, 'g', 10).toStdString() << "\n";
        if (fwd_ptr->i_total_used > state_.project.i_total + 1e-9) {
            oss << "· 本次试算采用的传动比：" << QString::number(fwd_ptr->i_total_used, 'g', 10).toStdString() << "\n";
        }
        oss << "· 打卡最大/能量误差：" << QString::number(fwd_ptr->max_cp_dist, 'f', 2).toStdString()
            << " mm (E=" << QString::number(fwd_ptr->cp_dist_energy, 'f', 2).toStdString() << ")\n"
            << "· 基圆 / 自交 / 实际点数：d=" << QString::number(state_.project.d, 'f', 1).toStdString()
            << "mm | " << fwd_ptr->crossing_count
            << " 处 | " << fwd_ptr->actual_cam.size() << " 点\n"
            << "· 前轮转角 max / RMS：" << QString::number(fwd_ptr->steer_max_abs_deg, 'f', 2).toStdString()
            << "° / " << QString::number(fwd_ptr->steer_rms_deg, 'f', 2).toStdString() << "°";
    } else {
        oss << "等待导入数据包或创建新工程。";
    }

    if (state_.reverse_result.has_value() && state_.reverse_result->ok && state_.reverse_result->forward_used.has_value()) {
        auto [fmax, smax] = compute_reverse_errors(*state_.reverse_result->forward_used, state_.reverse_result->reverse_result);
        oss << "\n· 反推闭环误差" << (state_.reverse_stale ? "[已过期]" : "")
            << "：前轮 " << QString::number(fmax, 'f', 3).toStdString()
            << " mm | 传感器 " << QString::number(smax, 'f', 3).toStdString()
            << " mm (segs=" << state_.reverse_result->used_segments_num << ")";
    }

    message_box_->setPlainText(QString::fromStdString(oss.str()));
}

const ForwardResult* MainWindow::displayedCamResult() const {
    if (state_.view_mode == 1 && state_.reverse_result && state_.reverse_result->ok && state_.reverse_result->forward_used)
        return &*state_.reverse_result->forward_used;
    return state_.forward_result ? &*state_.forward_result : nullptr;
}

void MainWindow::updateVisualsAndKpis() {
    const ForwardResult* fwd_ptr = state_.forward_result.has_value() ? &(*state_.forward_result) : nullptr;
    const ReverseResult* rev_ptr = (state_.reverse_result.has_value() && state_.reverse_result->ok)
        ? &state_.reverse_result->reverse_result : nullptr;

    const int max_frame = (fwd_ptr && !fwd_ptr->front_route.empty())
        ? static_cast<int>(fwd_ptr->front_route.size()) - 1 : 0;
    anim_index_ = std::clamp(anim_index_, -1, max_frame);

    const bool reverse = state_.view_mode == 1;
    track_canvas_->setAnimationPlaying(anim_index_ >= 0);
    track_canvas_->setSceneData(
        state_.project, fwd_ptr, rev_ptr, reverse,
        state_.edit_mode, state_.selected_row_1based, anim_index_);
    steer_plot_->setPlotData(fwd_ptr, rev_ptr, reverse, anim_index_);
    cam_profile_->setCamData(state_.project, displayedCamResult(), anim_index_, reverse && rev_ptr);
    updateMessagePanel();
}

void MainWindow::appendLog(const std::string& msg, const char* log_state) {
    const std::string ts = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss")).toStdString();
    const std::string line = "[" + ts + "] " + msg;
    state_.append_log(line);
    if (log_box_) {
        log_box_->setProperty("state", QLatin1String(log_state));
        repolish_widget(log_box_);
        log_box_->append(QString::fromStdString(line));
    }
}

void MainWindow::updateWindowTitle() {
    QString title = QStringLiteral("AI_Cam_Designer - ") + QString::fromStdString(state_.project_stem);
    if (state_.dirty) title += QStringLiteral(" *");
    setWindowTitle(title);
}

bool MainWindow::openProjectFile(const std::string& path, bool interactive) {
    if (state_.ai_running) {
        if (interactive) {
            QMessageBox::warning(this, QStringLiteral("提示"), QStringLiteral("AI 优化正在运行，请先停止后再导入工程。"));
        }
        return false;
    }

    ImportResult imp = import_project_unified(path);
    if (!imp.ok) {
        if (interactive) {
            QMessageBox::critical(this, QStringLiteral("导入失败"), QString::fromStdString(imp.error_message));
        }
        appendLog("导入失败: " + imp.error_message, "warning");
        return false;
    }

    state_.training = {};
    state_.project = std::move(imp.proj);
    state_.route_created_from_checkpoints = false;
    state_.baseline_project = state_.project;
    state_.project_path = path;
    state_.project_stem = QFileInfo(QString::fromStdString(path)).completeBaseName().toStdString();
    if (state_.project_stem.empty()) state_.project_stem = "untitled";
    file_name_edit_->setText(QString::fromStdString(state_.project_stem));
    state_.dirty = false;
    state_.custom_weights_dirty = false;
    state_.forward_result = std::move(imp.forward);
    state_.has_valid_forward = state_.forward_result.has_value();
    state_.reverse_result.reset();
    state_.reverse_stale = false;
    ++state_.reverse_epoch;
    state_.undo = UndoSnapshot{};
    state_.selected_row_1based = std::clamp(imp.line_num, 1, std::max(1, static_cast<int>(
        state_.edit_mode == 1 ? state_.project.control_points.size() : state_.project.checkpoints.size())));
    state_.view_mode = 0;
    reverse_pending_ = false;
    reverse_source_.reset();
    locked_reverse_.reset();
    reverse_debounce_timer_->stop();
    resetAnimation();
    setCarReferenceView(false);
    sim_status_label_->hide();

    for (const auto& w : imp.warnings) appendLog("校验警告: " + w, "warning");
    if (!imp.body_offset_warning.empty()) {
        appendLog("首帧车体偏置不一致: " + imp.body_offset_warning, "warning");
    }

    syncUiFromState();
    track_canvas_->fitToScene();
    cam_profile_->fitToProfile();
    appendLog("已导入工程: " + QFileInfo(QString::fromStdString(path)).fileName().toStdString(), "success");
    return true;
}

void MainWindow::onOpenProject() {
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("导入已取消：请先结束训练、动画或拖动", "warning");
        return;
    }
    const QString name = file_name_edit_->text().trimmed();
    if (!validFileStem(name)) {
        appendLog("导入已取消：文件名不能为空或包含路径或非法字符", "warning");
        return;
    }
    QStringList dirs = outputDirectories(QStringLiteral("数据包"));
    dirs << QDir::currentPath();
    const QStringList extensions = {QStringLiteral(".cam"), QStringLiteral(".mat"), QStringLiteral(".camx")};
    for (const QString& directory : dirs) {
        for (const QString& ext : extensions) {
            const QString path = QDir(directory).filePath(name.endsWith(ext, Qt::CaseInsensitive) ? name : name + ext);
            if (QFileInfo(path).isFile()) {
                openProjectFile(path.toStdString());
                return;
            }
        }
    }
    const QString initialDir = state_.project_path.empty() ? dirs.first()
        : QFileInfo(QString::fromStdString(state_.project_path)).absolutePath();
    const QString file = QFileDialog::getOpenFileName(this, QStringLiteral("导入项目"),
        QDir(initialDir).filePath(name), QStringLiteral("项目/数据包 (*.cam *.mat *.camx);;CAM (*.cam);;MAT (*.mat);;CAMX (*.camx)"));
    if (!file.isEmpty()) {
        openProjectFile(file.toStdString(), true);
    }
}

void MainWindow::onSaveProject() {
    if (state_.view_mode == 1) {
        appendLog("请先切回正向：反推草稿不保存", "warning");
        return;
    }
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("保存已取消：请先结束训练、动画或拖动", "warning");
        return;
    }
    const QString stem = file_name_edit_->text().trimmed();
    if (!validFileStem(stem)) {
        appendLog("保存已取消：文件名不能为空或包含路径或非法字符", "warning");
        return;
    }
    const QString initialDir = state_.project_path.empty() ? outputDirectories(QStringLiteral("数据包")).first()
        : QFileInfo(QString::fromStdString(state_.project_path)).absolutePath();
    const QString def_name = QDir(initialDir).filePath(stem + QStringLiteral(".cam"));
    const QString file = QFileDialog::getSaveFileName(
        this, QStringLiteral("保存项目"), def_name,
        QStringLiteral("CAM (*.cam);;CAMX JSON (*.camx);;MATLAB v5 (*.mat)"));
    if (file.isEmpty()) return;

    std::vector<ProjectDiagnostic> diags;
    std::string saved_path;
    std::string err;
    if (!save_project_unified(state_.project, file.toStdString(), diags, saved_path, err, state_.selected_row_1based)) {
        QMessageBox::critical(this, QStringLiteral("保存失败"), QString::fromStdString(err));
        appendLog("保存失败: " + err, "warning");
        return;
    }
    state_.project_path = saved_path;
    state_.project_stem = QFileInfo(QString::fromStdString(saved_path)).completeBaseName().toStdString();
    file_name_edit_->setText(QString::fromStdString(state_.project_stem));
    state_.baseline_project = state_.project;
    state_.dirty = false;
    updateWindowTitle();
    appendLog("已保存: " + QFileInfo(QString::fromStdString(saved_path)).fileName().toStdString(), "success");
}

bool MainWindow::rebuildRoute(RouteAction action) {
    if (state_.view_mode == 1) {
        appendLog("请先切回正向计算，再重建路线", "warning");
        return false;
    }
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("请先结束训练、动画或拖动，再重建路线", "warning");
        return false;
    }
    CamProject project = state_.project;
    RouteInitResult init_res = create_control_points_from_checkpoints(project);
    if (!init_res.ok) {
        if (action == RouteAction::Create)
            QMessageBox::warning(this, QStringLiteral("创建路线失败"), QString::fromStdString(init_res.message));
        appendLog("重建路线失败：" + init_res.message, "warning");
        return false;
    }
    // A reset may preview a higher ratio but must not write it into the project.
    auto fwd = action == RouteAction::Create
        ? evaluate_project_forward(project)
        : evaluate_forward_with_retry(project.control_points, build_route_params(project));
    if (fwd.front_route.empty()) {
        appendLog("重建路线失败，已保留原结果。" + fwd.geometry_error, "warning");
        return false;
    }
    // A second click on Reset must not discard the trained route in Undo.
    if (action == RouteAction::Create || !state_.route_created_from_checkpoints ||
        !projects_numerically_equal(project, state_.project))
        save_undo_snapshot(state_);
    state_.project = std::move(project);
    state_.training = {};
    state_.has_valid_forward = true;
    state_.forward_result = std::move(fwd);
    state_.reverse_result.reset();
    state_.reverse_stale = true;
    ++state_.reverse_epoch;
    state_.dirty = !projects_numerically_equal(state_.project, state_.baseline_project);
    state_.route_created_from_checkpoints = true;
    resetAnimation();
    setCarReferenceView(false);
    sim_status_label_->clear();
    sim_status_label_->hide();
    if (init_res.vc_angle_snapped)
        appendLog("发车角度已按首段方向自动调整为 " + fmt_num(state_.project.vc_angle).toStdString() + "°");
    return true;
}

void MainWindow::onResetCalculation() {
    if (!rebuildRoute(RouteAction::Reset)) return;
    syncUiFromState();
    onFitViews();
    appendLog("已重置计算，保留当前工程和参数。可按 Ctrl+Z 撤销。", "success");
}

void MainWindow::onCreateRouteFromCheckpoints() {
    const QString stem = file_name_edit_->text().trimmed();
    if (!validFileStem(stem)) {
        appendLog("创建失败：文件名不能为空或包含路径或非法字符", "warning");
        return;
    }
    if (!rebuildRoute(RouteAction::Create)) return;
    QString error;
    for (const auto& diagnostic : lint_project(state_.project)) {
        if (diagnostic.severity == 1) {
            error = QString::fromStdString(diagnostic.message);
            break;
        }
    }
    QString path;
    if (error.isEmpty()) {
        std::string bytes, encoding_error;
        if (encode_cam_file(state_.project, bytes, encoding_error))
            path = writeOutput(QStringLiteral("数据包"), stem + QStringLiteral(".cam"),
                               QByteArray::fromStdString(bytes), false, error);
        else error = QString::fromStdString(encoding_error);
    }
    if (path.isEmpty()) {
        appendLog((QStringLiteral("已生成路线。") + error).toStdString(), "warning");
    } else {
        state_.project_path = path.toStdString();
        state_.project_stem = stem.toStdString();
        state_.baseline_project = state_.project;
        state_.dirty = false;
        appendLog(QStringLiteral("数据包已创建：%1").arg(QDir::toNativeSeparators(path)).toStdString(), "success");
    }
    syncUiFromState();
    track_canvas_->fitToScene();
}

void MainWindow::onToggleDataMode() {
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("切换已取消：请先停止当前操作", "warning");
        return;
    }
    state_.edit_mode = (state_.edit_mode == 0) ? 1 : 0;
    state_.selected_row_1based = 1;
    syncUiFromState();
}

namespace {
void invalidate_table_geometry(AppState& state) {
    state.route_created_from_checkpoints = false;
    state.dirty = true;
    state.has_valid_forward = false;
    state.forward_result.reset();
    state.reverse_result.reset();
    state.reverse_stale = true;
    ++state.reverse_epoch;
}
} // namespace

void MainWindow::onInsertPoint() {
    if (state_.ai_running || dragInProgress()) return;
    const int target_row = std::max(1, line_num_edit_->text().toInt());
    resetAnimation();
    save_undo_snapshot(state_);
    state_.selected_row_1based = insert_point(state_.project, state_.edit_mode, target_row);
    reverse_debounce_timer_->stop();
    invalidate_table_geometry(state_);
    appendLog((state_.edit_mode == 0 ? "已新增打卡点，插入位置：第 " : "已新增控制点，插入位置：第 ") +
              std::to_string(state_.selected_row_1based) + " 行");
    syncUiFromState();
}

void MainWindow::onDeletePoint() {
    if (state_.ai_running || dragInProgress()) return;
    const int count = static_cast<int>(state_.edit_mode == 0 ? state_.project.checkpoints.size()
                                                             : state_.project.control_points.size());
    const int target_row = std::clamp(line_num_edit_->text().toInt(), 1, std::max(1, count));
    auto edited = state_.project;
    auto del = delete_point(edited, state_.edit_mode, target_row);
    if (!del.ok) {
        if (count == 0) appendLog("删除行失败：表格为空", "warning");
        else if (state_.edit_mode == 0) appendLog("无法继续删除，至少要保留4个启用的打卡点", "warning");
        else appendLog("至少保留" + std::to_string(state_.project.bezier_index + 2) + "个控制点", "warning");
        return;
    }
    resetAnimation();
    save_undo_snapshot(state_);
    state_.project = std::move(edited);
    state_.selected_row_1based = del.new_selected_row;
    reverse_debounce_timer_->stop();
    invalidate_table_geometry(state_);
    appendLog((state_.edit_mode == 0 ? "已删除打卡点，删除位置：第 " : "已删除控制点，删除位置：第 ") +
              std::to_string(target_row) + " 行");
    syncUiFromState();
}

void MainWindow::onPointsTableCellChanged(int row, int col) {
    if (updating_ui_ || col == 0) return;
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        populatePointsTable();
        return;
    }
    const bool checkpoints = state_.edit_mode == 0;
    const auto& project = state_.project;
    const size_t count = checkpoints ? project.checkpoints.size() : project.control_points.size();
    const auto* item = data_table_->item(row, col);
    if (!item || row < 0 || static_cast<size_t>(row) >= count) return;

    double coordinate = 0.0;
    int weight = 0;
    bool valid = true;
    if (col == 1 || col == 2) {
        coordinate = item->text().toDouble(&valid);
        valid = valid && std::isfinite(coordinate);
        coordinate = col == 1 ? std::clamp(coordinate, project.xmin, project.xmax)
                              : std::clamp(coordinate, project.ymin, project.ymax);
    } else if (checkpoints && col == 4) {
        weight = std::clamp(item->text().toInt(&valid), 0, 10);
    } else if (!checkpoints || col != 3) {
        return;
    }
    if (!valid) {
        populatePointsTable();
        return;
    }

    CamProject candidate = project;
    bool rebuilt_from_checkpoints = state_.route_created_from_checkpoints;
    if (checkpoints) {
        const auto& original = project.checkpoints[row];
        auto& edited = candidate.checkpoints[row];
        if (col == 1) edited.x = coordinate;
        if (col == 2) edited.y = coordinate;
        if (col == 3) edited.name = item->text().toStdString();
        if (col == 4) {
            edited.weight = weight;
            edited.enabled = weight > 0;
        }
        if (edited == original) {
            populatePointsTable();
            return;
        }
        const bool geometry_changed = edited.is_active() != original.is_active() ||
            (edited.is_active() && (edited.x != original.x || edited.y != original.y));
        if (!geometry_changed || !state_.has_valid_forward || !state_.forward_result) {
            save_undo_snapshot(state_);
            state_.project = std::move(candidate);
            state_.dirty = true;
            if (col == 4) {
                appendLog(geometry_changed ? "打卡点启用状态已更新，当前无路线"
                                           : "打卡点权重已更新，只影响 AI 评分");
            }
            syncUiFromState();
            return;
        }
        const auto action = smart_commit_checkpoints(project.checkpoints, candidate,
                                                     state_.forward_result->sensor_path);
        if (action == CheckpointCommitAction::RebuildRoute) {
            if (!state_.route_created_from_checkpoints)
                appendLog("控制点包含手工/导入/AI 调整，按新点集重建控制点和路线");
            auto rebuilt = create_control_points_from_checkpoints(candidate);
            rebuilt_from_checkpoints = rebuilt.ok;
            if (!rebuilt.ok) {
                appendLog("打卡点修改失败，保留原路线", "warning");
                populatePointsTable();
                return;
            }
        }
    } else {
        auto& point = candidate.control_points[row];
        double& axis = col == 1 ? point.x : point.y;
        if (axis == coordinate) {
            populatePointsTable();
            return;
        }
        axis = coordinate;
    }
    ForwardResult updated = evaluate_project_forward(candidate);
    if (state_.has_valid_forward && updated.front_route.empty()) {
        appendLog("点位修改后重算失败，保留原路线", "warning");
        populatePointsTable();
        return;
    }
    save_undo_snapshot(state_);
    state_.project = std::move(candidate);
    invalidate_table_geometry(state_);
    state_.route_created_from_checkpoints = checkpoints && rebuilt_from_checkpoints;
    state_.has_valid_forward = !updated.front_route.empty();
    if (state_.has_valid_forward) state_.forward_result = std::move(updated);
    if (state_.has_valid_forward && state_.view_mode == 1) reverse_debounce_timer_->start();
    syncUiFromState();
}

void MainWindow::onPointsTableSelectionChanged() {
    if (updating_ui_) return;
    const auto ranges = data_table_->selectedRanges();
    if (!ranges.isEmpty()) {
        state_.selected_row_1based = ranges.front().topRow() + 1;
        if (line_num_edit_) {
            line_num_edit_->setText(QString::number(state_.selected_row_1based));
        }
        updateVisualsAndKpis();
    }
}

bool MainWindow::beginDragPreview() {
    const char* reason = nullptr;
    if (dragInProgress()) reason = "已有拖动正在进行";
    else if (state_.view_mode == 1) reason = "反推模式禁止拖动";
    else if (state_.ai_running) reason = "训练中禁止拖动";
    else if (anim_playing_) reason = "动画中禁止拖动";
    else if (!state_.has_valid_forward || state_.project.control_points.size() < 2)
        reason = "没有可拖动的正算路线";
    if (reason) {
        appendLog(reason, "warning");
        return false;
    }
    resetAnimation();
    drag_snapshot_ = {true, state_.project, state_.forward_result,
                      state_.has_valid_forward, state_.reverse_stale, state_.route_created_from_checkpoints,
                      state_.training};
    return true;
}

void MainWindow::finishDragPreview(bool committed) {
    if (committed) {
        if (drag_session_) {
            state_.undo = std::move(drag_snapshot_);
            state_.route_created_from_checkpoints = false;
        }
        state_.has_valid_forward = true;
        state_.dirty = !projects_numerically_equal(state_.project, state_.baseline_project);
        state_.reverse_stale = true;
        ++state_.reverse_epoch;
    } else {
        state_.project = std::move(*drag_snapshot_.project);
        state_.forward_result = std::move(drag_snapshot_.forward_result);
        state_.has_valid_forward = drag_snapshot_.has_valid_forward;
        state_.reverse_stale = drag_snapshot_.reverse_stale;
    }
    drag_session_.reset();
    drag_snapshot_ = {};
    dragged_car_part_ = 0;
    state_.saved_segments_before_drag = 0;
    syncUiFromState();
}

void MainWindow::onControlDragAction(int index, double wx, double wy, int phase) {
    if (phase == 0) {
        if (!beginDragPreview()) return;
        drag_session_ = std::make_unique<ControlPointDragSession>(state_.project);
        if (!drag_session_->begin(index, wx, wy)) {
            finishDragPreview(false);
            return;
        }
    } else if (!drag_session_ || drag_session_->drag_index() != index) {
        return;
    } else if (phase == 1) {
        if (!drag_session_->move(wx, wy)) return;
    } else if (phase == 2) {
        auto [ok, msg] = drag_session_->commit();
        if (ok) state_.forward_result = drag_session_->preview_forward();
        finishDragPreview(ok);
        appendLog(msg, ok ? "success" : "warning");
        return;
    } else {
        if (phase == 3) {
            finishDragPreview(false);
            appendLog("拖动已取消");
        }
        return;
    }
    state_.project.control_points[static_cast<size_t>(index)] = drag_session_->candidate_pos();
    state_.forward_result = drag_session_->preview_forward();
    if (phase == 0) syncUiFromState();
    else updateVisualsAndKpis();
}

void MainWindow::onCarPartDragAction(int part, double body_x, double body_y, int phase) {
    if (phase == 0) {
        if (part < 1 || part > 3 || !beginDragPreview()) return;
        dragged_car_part_ = part;
        state_.saved_segments_before_drag = state_.project.segments_num;
    } else if (!dragInProgress() || dragged_car_part_ != part) {
        return;
    }
    if (phase == 3) {
        finishDragPreview(false);
        appendLog("拖动已取消");
        return;
    }
    if (phase == 2) {
        // A release commits the last geometry that actually produced a valid preview.
        const auto& project = state_.project;
        const Vec2 pos = part == 1 ? Vec2{project.driving_x, project.driving_y} :
                         part == 2 ? Vec2{project.driven_x, project.driven_y} :
                                     Vec2{project.sensor_x, project.sensor_y};
        auto res = commit_car_part_drag(state_.project, part, pos.x, pos.y, state_.saved_segments_before_drag);
        if (res.ok) state_.forward_result = std::move(res.forward);
        finishDragPreview(res.ok);
        appendLog(res.message, res.ok ? "success" : "warning");
        return;
    }
    if (phase != 0 && phase != 1) return;

    if (!std::isfinite(body_x) || !std::isfinite(body_y)) {
        if (phase == 0) finishDragPreview(false);
        return;
    }
    const int base_segments = std::max(1, state_.saved_segments_before_drag);
    const int min_segments = std::min(3, base_segments);
    const int spans = static_cast<int>(state_.project.control_points.size() - 1);
    int segments = std::clamp(5000 / spans, min_segments, base_segments);
    if (phase == 1) segments = std::min(segments, state_.project.segments_num);
    const double x = std::round(body_x * 10) / 10;
    const double y = std::round(body_y * 10) / 10;
    CamProject candidate = state_.project;
    CarPartDragResult preview;
    for (int attempt = 0; attempt < 4; ++attempt) {
        preview = commit_car_part_drag(candidate, part, x, y, segments);
        if (!preview.ok) break;
        const auto count = preview.forward->front_route.size();
        if (count <= 5000 || segments == min_segments) break;
        segments = std::clamp(static_cast<int>(5000.0 * segments / count), min_segments, segments - 1);
    }
    if (!preview.ok) {
        if (phase == 0) finishDragPreview(false);
        return;
    }
    state_.project = std::move(candidate);
    state_.forward_result = std::move(preview.forward);
    const char* x_field = part == 1 ? "driving_x" : part == 2 ? "driven_x" : "sensor_x";
    const char* y_field = part == 1 ? "driving_y" : part == 2 ? "driven_y" : "sensor_y";
    field_edits_.at(x_field)->setText(QString::number(x, 'g', 10));
    field_edits_.at(y_field)->setText(QString::number(part == 1 ? state_.project.driving_y : y, 'g', 10));
    updateVisualsAndKpis();
}

void MainWindow::onResetWeights() {
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("默认权重已取消：请先结束训练、动画或拖动", "warning");
        return;
    }
    reset_default_weights(state_.project);
    state_.custom_weights_dirty = false;
    state_.dirty = !projects_numerically_equal(state_.project, state_.baseline_project);
    syncUiFromState();
    appendLog("权重已应用预设：默认。权重是指数，数值越大，该项越优先。");
}

void MainWindow::onUndo() {
    if (state_.ai_running || anim_playing_ || dragInProgress()) return;
    if (!apply_undo(state_)) {
        appendLog("无可用的撤销快照", "warning");
        return;
    }
    ++state_.reverse_epoch;
    reverse_debounce_timer_->stop();
    if (state_.view_mode == 1) {
        state_.reverse_stale = true;
        reverse_debounce_timer_->start();
    } else {
        sim_status_label_->setText(QString::fromStdString(state_.training.status));
        sim_status_label_->setVisible(!state_.training.status.empty());
    }
    resetAnimation();
    syncUiFromState();
    appendLog("已撤销上一步操作");
}

void MainWindow::onFitViews() {
    track_canvas_->fitToScene();
    cam_profile_->fitToProfile();
}

void MainWindow::onToggleCarRef() {
    setCarReferenceView(cam_profile_->displayMode() == 0);
}

void MainWindow::setCarReferenceView(bool enabled) {
    if (!cam_profile_ || !track_canvas_) return;
    cam_profile_->setDisplayMode(enabled ? 1 : 0);
    track_canvas_->setCarReferenceView(enabled);
    if (car_ref_btn_) {
        const QSignalBlocker b(car_ref_btn_);
        car_ref_btn_->setChecked(enabled);
    }
}

void MainWindow::onWaitAi() {
    if (!state_.ai_running) {
        appendLog("当前没有正在运行的 AI；等待仅在训练中有效");
        return;
    }
    const bool wait = !ai_stop_requests_.at_local_optimum.load();
    setAiStopRequests(ai_stop_requests_.after_round.load(), wait);
    appendLog(wait ? "已按下等待；AI 会在下一次局部最优时跳出" : "已取消等待，继续训练");
}

void MainWindow::setAiStopRequests(bool after_round, bool at_local_optimum) {
    ai_stop_requests_.after_round.store(after_round);
    ai_stop_requests_.at_local_optimum.store(at_local_optimum);
    wait_btn_->setProperty("state", at_local_optimum && !after_round ? QStringLiteral("warning") : QString());
    stop_btn_->setProperty("state", after_round ? QStringLiteral("warning") : QString());
    repolish_widget(wait_btn_);
    repolish_widget(stop_btn_);
}

void MainWindow::onStartAi() {
    if (state_.view_mode == 1) {
        appendLog("AI 设计已取消：请先切回正向（反推草稿不导出/不保存）", "warning");
        return;
    }
    if (dragInProgress()) {
        appendLog("已取消：请先结束控制点/小车拖动");
        return;
    }
    if (anim_playing_) {
        appendLog("已取消：动画正在播放，请先停止");
        return;
    }
    if (state_.ai_running) {
        appendLog("已取消：AI 正在运行，请先停止或等待");
        return;
    }
    if (state_.project.control_points.size() < 3) {
        appendLog("无法启动 AI 设计：控制点不足", "warning");
        return;
    }
    if (state_.project.gradient.empty() ||
        std::count_if(state_.project.checkpoints.begin(), state_.project.checkpoints.end(),
                      [](const Checkpoint& cp) { return cp.is_active(); }) < 2) {
        appendLog("无法启动 AI 设计：需要梯度数据和至少两个启用的打卡点", "warning");
        return;
    }
    CamProject training = state_.project;
    prepare_ai_training(training);
    const RouteParams snap_params = build_route_params(training);
    if (short_route_->isChecked())
        training.segments_num = short_route_segments(snap_params.segments_num, training.control_points.size());
    const auto initial = evaluate_forward_with_retry(training.control_points, build_route_params(training));
    if (!initial.geometry_error.empty()) {
        appendLog("无法启动 AI 设计：" + initial.geometry_error, "warning");
        return;
    }
    if (short_route_->isChecked() && initial.i_total_used != training.i_total) {
        appendLog("打卡优先需要按工程总传动比验证路线，当前设置无法完成这条路线。", "warning");
        return;
    }
    if (ai_thread_.joinable()) ai_thread_.join();

    resetAnimation();
    save_undo_snapshot(state_);
    const auto original_segments = state_.project.segments_num;
    const auto original_step = state_.project.gradient_force;
    state_.project = std::move(training);
    if (original_segments != state_.project.segments_num || original_step != state_.project.gradient_force) {
        appendLog(QStringLiteral("AI 启动参数：每段采样 %1，搜索步长 %2，平滑强度 %3")
                  .arg(state_.project.segments_num).arg(state_.project.gradient_force)
                  .arg(state_.project.smooth_rate).toStdString());
    }
    training_clock_.start();
    training_refresh_timer_.start();
    state_.ai_running = true;
    syncUiFromState();
    track_canvas_->setAiGradientStep(state_.project.gradient_force);
    updateEditingLock();
    setCarReferenceView(false);
    setAiStopRequests(false, false);

    ai_btn_->setProperty("state", QStringLiteral("busy"));
    repolish_widget(ai_btn_);
    sim_status_label_->setText(QStringLiteral("AI 优化启动中..."));
    sim_status_label_->show();
    appendLog("开始 AI 优化...", "busy");

    const CamProject snap_proj = state_.project;
    AiOptions snap_opts = build_ai_options(snap_proj);
    snap_opts.prefer_short_route = short_route_->isChecked();
    snap_opts.worker_threads = training_threads_->value();
    std::string autosave_base;
    if (!state_.project_path.empty()) {
        autosave_base = QFileInfo(QString::fromStdString(state_.project_path)).absolutePath().toStdString();
    } else {
        autosave_base = std::filesystem::temp_directory_path().string();
    }

    const auto stem = state_.project_stem;
    const auto main_path = ai_main_cam_path(state_.project_path);
    std::string initial_error;
    if (!main_path.empty() && !savePrimaryCam(snap_proj, main_path, initial_error))
        appendLog("AI 启动时主工程保存失败：" + initial_error, "warning");
    ai_thread_ = std::thread([this, snap_proj, snap_params, snap_opts, autosave_base, stem, main_path]() {
        std::string last_save_error;
        AppState preview_state;
        preview_state.project = snap_proj;
        int previewed_route_change = -1;
        OptimizeResult res = optimize_route(
            snap_proj.control_points,
            snap_proj.gradient,
            snap_params,
            snap_opts,
            [this, &preview_state, &previewed_route_change](const OptimizeProgress& prog) {
                if (closing_.load()) return;
                AiPreview frame{prog, {}};
                if (!prog.protected_route || previewed_route_change != prog.last_route_change) {
                    frame.forward = handle_ai_progress_tick(preview_state, prog);
                    previewed_route_change = prog.last_route_change;
                }
                bool enqueue;
                {
                    std::lock_guard lock(ai_preview_mutex_);
                    enqueue = !ai_preview_.has_value();
                    if (prog.protected_route && !frame.forward && ai_preview_)
                        frame.forward = std::move(ai_preview_->forward);
                    ai_preview_ = std::move(frame);
                }
                if (enqueue) QMetaObject::invokeMethod(this, &MainWindow::displayLatestAiRound, Qt::QueuedConnection);
            },
            &closing_, &ai_stop_requests_,
            [&](int round, const auto& points, const auto& gradient, double ratio) {
                if (closing_.load()) return;
                CamProject checkpoint = snap_proj;
                checkpoint.control_points = points;
                checkpoint.gradient = gradient;
                checkpoint.i_total = ratio;
                std::string error, main_error;
                autosave_ai_checkpoint(checkpoint, round, autosave_base, stem, &error);
                if (!main_path.empty() && !savePrimaryCam(checkpoint, main_path, main_error)) {
                    if (!error.empty()) error += " / ";
                    error += main_error;
                }
                if (!error.empty() && error != last_save_error) {
                    QMetaObject::invokeMethod(this, [this, error, round] {
                        appendLog("AI 第 " + std::to_string(round) + " 轮保存失败：" + error, "warning");
                    }, Qt::QueuedConnection);
                }
                last_save_error = std::move(error);
            },
            [this, total = snap_opts.train_times](int round) {
                QMetaObject::invokeMethod(this, [this, round, total] {
                    if (closing_.load() || !state_.ai_running || ai_stop_requests_.after_round.load()) return;
                    sim_status_label_->setText(QStringLiteral("AI 轮次 %1/%2 | 正在加密校验联合移动").arg(round).arg(total));
                }, Qt::QueuedConnection);
            });

        CamProject final_project = snap_proj;
        final_project.control_points = res.final_control;
        final_project.gradient = res.final_gradient;
        final_project.i_total = std::max(snap_proj.i_total, res.best_i_total);
        if (res.score_history.size() > 1) {
            final_project.segments_num = std::clamp(res.final_segments, 3, max_segments_for_controls(res.final_control.size()));
            final_project.gradient_force = std::isfinite(res.resume_step) && res.resume_step > 0.0 ? res.resume_step : 16.0;
            final_project.smooth_rate = std::isfinite(res.resume_smooth_rate) && res.resume_smooth_rate > 0.0 ? res.resume_smooth_rate : 0.7;
        }
        std::string final_error;
        const bool saved = savePrimaryCam(final_project, main_path, final_error);
        if (closing_.load()) return;
        std::optional<ForwardResult> initial_forward;
        if (res.score_history.size() <= 1)
            initial_forward = evaluate_forward_with_retry(final_project.control_points, build_route_params(final_project));
        QMetaObject::invokeMethod(this, [this, res = std::move(res), project = std::move(final_project),
                                        initial_forward = std::move(initial_forward), saved, final_error]() mutable {
            if (closing_.load()) return;
            // The project saves the next sampling density. Keep the geometry of the round just scored.
            displayLatestAiRound();
            if (initial_forward) state_.forward_result = std::move(initial_forward);
            state_.training.elapsed_ms = training_clock_.elapsed();
            training_refresh_timer_.stop();
            state_.ai_running = false;
            track_canvas_->setAiGradientStep(std::nullopt);
            updateEditingLock();
            ai_btn_->setProperty("state", QString());
            repolish_widget(ai_btn_);
            setAiStopRequests(false, false);

            state_.project = std::move(project);
            state_.has_valid_forward = state_.forward_result && !state_.forward_result->front_route.empty();
            if (!final_error.empty()) appendLog("AI 完成后主工程保存失败：" + final_error, "warning");
            const bool saved_current = saved && QFileInfo(QString::fromStdString(state_.project_path))
                .suffix().compare(QStringLiteral("cam"), Qt::CaseInsensitive) == 0;
            state_.route_created_from_checkpoints = false;
            state_.dirty = !saved_current;
            if (saved_current) state_.baseline_project = state_.project;
            state_.reverse_stale = true;
            ++state_.reverse_epoch;
            QString result = res.converged ? QStringLiteral("AI 已收敛") : QStringLiteral("AI 完成");
            if (res.stop_reason == OptimizeStopReason::AtLocalOptimum)
                result = QStringLiteral("AI 已在局部最优处停止");
            if (res.stop_reason == OptimizeStopReason::AfterRound || res.cancelled)
                result = QStringLiteral("训练已停止");
            if (res.stop_reason == OptimizeStopReason::NoFiniteCandidate) {
                result = short_route_->isChecked() && res.score_history.size() == 1
                    ? QStringLiteral("起始路线无法按当前工程参数完成正反推打卡校验")
                    : QStringLiteral("AI 已停止，候选路线评分均无效");
            }
            const auto rounds = res.score_history.empty() ? 0 : res.score_history.size() - 1;
            sim_status_label_->setText(rounds == 0 ? result + QStringLiteral(" | 未完成有效轮次")
                : QStringLiteral("%1 | 保留第 %2 轮 | 本轮 %3 | 最佳 %4 | %5 线程").arg(result).arg(rounds)
                    .arg(res.score_history.back(), 0, 'g', 6).arg(res.best_score, 0, 'g', 6).arg(res.last_worker_threads)
                    + routeChangeNote(res.last_route_change, res.worst_visit_mm));
            state_.training.status = sim_status_label_->text().toStdString();
            appendLog(state_.training.status,
                      res.stop_reason == OptimizeStopReason::NoFiniteCandidate ? "warning" : "success");
            syncUiFromState();
        }, Qt::QueuedConnection);
    });
}

void MainWindow::displayLatestAiRound() {
    std::optional<AiPreview> frame;
    {
        std::lock_guard lock(ai_preview_mutex_);
        frame.swap(ai_preview_);
    }
    if (!frame || closing_.load() || !state_.ai_running) return;
    const auto& prog = frame->progress;
    state_.project.control_points = std::move(frame->progress.current_control);
    state_.project.gradient = std::move(frame->progress.current_gradient);
    const bool redraw = !prog.protected_route || frame->forward.has_value();
    if (redraw) state_.forward_result = std::move(frame->forward);
    if (std::isfinite(prog.i_total_shared) && prog.i_total_shared > state_.project.i_total + 1e-9) {
        state_.project.i_total = prog.i_total_shared;
        field_edits_.at("i_total")->setText(QString::number(state_.project.i_total, 'g', 12));
    }
    state_.has_valid_forward = state_.forward_result && !state_.forward_result->front_route.empty();
    state_.dirty = true;
    track_canvas_->setAiGradientStep(prog.step);
    if (redraw && state_.edit_mode == 1) {
        const QSignalBlocker blocker(data_table_);
        for (int row = 0; row < data_table_->rowCount(); ++row) {
            const auto& pt = state_.project.control_points.at(row);
            data_table_->item(row, 1)->setText(QString::number(pt.x, 'g', 12));
            data_table_->item(row, 2)->setText(QString::number(pt.y, 'g', 12));
        }
    }
    sim_status_label_->setText(QStringLiteral("AI 轮次 %1/%2 | 本轮 %3 | 最佳 %4 | 最大位移 %5 mm | %6 线程%7")
        .arg(prog.round).arg(prog.total_rounds).arg(prog.current_score, 0, 'g', 5)
        .arg(prog.best_score, 0, 'g', 5).arg(prog.max_control_move, 0, 'g', 3).arg(prog.worker_threads)
        .arg(prog.measuring_threads ? QStringLiteral("（测速中）") : QString()) + routeChangeNote(prog.last_route_change, prog.worst_visit_mm));
    if (redraw) updateVisualsAndKpis();
}

void MainWindow::onStopAi() {
    const bool stopped_animation = anim_playing_;
    if (stopped_animation) onToggleAnimation();
    if (!state_.ai_running) {
        if (!stopped_animation) appendLog("当前没有可停止的任务");
        return;
    }
    const bool stop = !ai_stop_requests_.after_round.load();
    setAiStopRequests(stop, false);
    if (stop) sim_status_label_->setText(QStringLiteral("正在停止，保留已验收路线…"));
    appendLog(stop ? "已请求停止训练，保留已验收路线" : "已取消停止，继续训练",
              stop ? "warning" : "normal");
}

void MainWindow::onToggleReverseMode() {
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("切换已取消：请先结束训练、动画或拖动", "warning");
        return;
    }
    if (state_.view_mode == 1) {
        if (!reverse_source_) return;
        state_.view_mode = 0;
        state_.project = reverse_source_->project;
        state_.training = reverse_source_->training;
        state_.route_created_from_checkpoints = reverse_source_->route_created_from_checkpoints;
        state_.has_valid_forward = reverse_source_->has_valid_forward;
        state_.forward_result = reverse_source_->forward_result;
        state_.dirty = reverse_source_->dirty;
        state_.custom_weights_dirty = reverse_source_->custom_weights_dirty;
        state_.undo = reverse_source_->undo;
        state_.selected_row_1based = reverse_source_->selected_row_1based;
        state_.edit_mode = reverse_source_->edit_mode;
        state_.reverse_result.reset();
        state_.reverse_stale = false;
        ++state_.reverse_epoch;
        reverse_pending_ = false;
        reverse_source_.reset();
        locked_reverse_.reset();
        reverse_debounce_timer_->stop();
        sim_status_label_->hide();
        syncUiFromState();
        appendLog("模式切换：正向计算（参数已恢复）");
        return;
    }
    if (!state_.has_valid_forward || !state_.forward_result ||
        state_.forward_result->actual_cam.size() < 2 || state_.forward_result->front_route.empty()) {
        appendLog("反推失败：没有可用凸轮/路线", "warning");
        return;
    }
    resetAnimation();
    setCarReferenceView(false);
    reverse_source_ = std::make_shared<const AppState>(state_);
    locked_reverse_.reset();
    state_.view_mode = 1;
    state_.reverse_stale = true;
    ++state_.reverse_epoch;
    syncUiFromState();
    launchReverseWorker();
}

void MainWindow::launchReverseWorker() {
    if (closing_.load() || state_.view_mode != 1 || !reverse_source_) return;
    if (reverse_running_) {
        reverse_pending_ = true;
        return;
    }
    reverse_pending_ = false;
    reverse_running_ = true;
    if (reverse_thread_.joinable()) reverse_thread_.join();
    const int req_epoch = ++state_.reverse_epoch;
    auto snap_proj = state_.project;
    auto snap_fwd = locked_reverse_ ? std::optional<ForwardResult>{} : state_.forward_result;
    sim_status_label_->setText(locked_reverse_ ? QStringLiteral("反推：重放路线") :
                                                QStringLiteral("反推：加密采样中"));
    sim_status_label_->show();

    reverse_thread_ = std::thread([this, req_epoch, source = reverse_source_, locked = locked_reverse_,
                                   project = std::move(snap_proj), forward = std::move(snap_fwd)]() {
        auto res = std::make_shared<ReverseAutoDenseResult>(locked
            ? replay_locked_reverse(project, *locked)
            : run_reverse_simulation_auto_dense(source->project, nullptr, nullptr, forward ? &*forward : nullptr));
        if (closing_.load()) return;
        QMetaObject::invokeMethod(this, [this, req_epoch, source, result = std::move(res)]() {
            reverse_running_ = false;
            if (closing_.load() || state_.view_mode != 1) return;
            const auto& res = *result;
            if (source == reverse_source_ && !locked_reverse_ && res.ok) locked_reverse_ = result;
            if (source != reverse_source_ || req_epoch != state_.reverse_epoch || reverse_pending_) {
                if (reverse_pending_) launchReverseWorker();
                return;
            }
            if (!res.ok) {
                state_.reverse_stale = true;
                sim_status_label_->setText(QStringLiteral("反推失败"));
                appendLog("反推仿真失败: " + res.error_message, "warning");
                return;
            }
            apply_async_reverse_completion(state_, req_epoch, res);
            auto [fmax, smax] = res.forward_used.has_value()
                ? compute_reverse_errors(*res.forward_used, res.reverse_result)
                : std::make_pair(0.0, 0.0);
            sim_status_label_->setText(
                QStringLiteral("反推 seg=%1 | 前轮差 %2mm | 传感差 %3mm")
                    .arg(res.used_segments_num)
                    .arg(fmax, 0, 'f', 2)
                    .arg(smax, 0, 'f', 2));
            appendLog(res.used_cached_steer ? "反推重放完成" : "反推仿真完成", "success");
            syncUiFromState();
        }, Qt::QueuedConnection);
    });
}

void MainWindow::onExportContour() {
    if (state_.view_mode == 1) {
        appendLog("反推草稿不导出，请先切回正向", "warning");
        return;
    }
    if (state_.ai_running || anim_playing_ || dragInProgress()) {
        appendLog("导出已取消：请先结束训练、动画或拖动", "warning");
        return;
    }
    int exp_type = state_.project.export_type;
    if (export_type_edit_) {
        bool ok = false;
        int v = export_type_edit_->text().trimmed().toInt(&ok);
        if (ok) exp_type = std::clamp(v, 1, 10);
    }
    const std::string format = export_format_combo_->currentData().toString().toStdString();
    QString base_name = file_name_edit_->text().trimmed();
    if (base_name.isEmpty()) base_name = QStringLiteral("case");
    base_name.replace(QRegularExpression(QStringLiteral(R"([<>:"/\\|?*\x00-\x1f])")), QStringLiteral("_"));
    const QString name = base_name + QStringLiteral("_") + QString::fromUtf8(export_curve_name(exp_type))
        + QStringLiteral(".") + QString::fromLatin1(export_file_extension(format));
    const RouteParams params = build_route_params(state_.project);
    auto [exp_fwd, used_seg] = prepare_export_contour(state_.project.control_points, params, exp_type);
    if (exp_type >= 3 && !exp_fwd.geometry_error.empty()) {
        appendLog("导出失败：" + exp_fwd.geometry_error, "warning");
        return;
    }
    const auto pts = extract_export_points(exp_fwd, state_.project, exp_type);
    if (pts.empty()) {
        appendLog("导出失败：当前类型没有可导出的点", "warning");
        return;
    }
    const QByteArray contents = QByteArray::fromStdString(format_export_text(pts, exp_type, format));
    QString error;
    QString path = writeOutput(QStringLiteral("导出数据"), name, contents, true, error);
    if (path.isEmpty()) {
        appendLog(QStringLiteral("自动导出失败：%1").arg(error).toStdString(), "warning");
        QDir directory = QFileInfo(QString::fromStdString(state_.project_path)).absoluteDir();
        path = QFileDialog::getSaveFileName(this, QStringLiteral("选择可写的导出位置"),
            directory.filePath(name), QStringLiteral("导出文件 (*.%1)").arg(QFileInfo(name).suffix()));
        if (path.isEmpty()) {
            appendLog("已取消导出");
            return;
        }
        if (!writeExportFile(path, contents, error)) {
            appendLog(QStringLiteral("导出失败：%1").arg(error).toStdString(), "warning");
            return;
        }
    }
    const auto point_count = format == "txt_sw" ? static_cast<size_t>(contents.count('\n')) : pts.size();
    appendLog(QStringLiteral("导出完成：%1（%2 点，每段采样 %3）")
        .arg(QDir::toNativeSeparators(path)).arg(point_count).arg(used_seg).toStdString(), "success");
    if (exp_type == 10) {
        const auto flagged = std::count_if(exp_fwd.crossing_flags.begin(), exp_fwd.crossing_flags.end(),
                                           [](int flag) { return flag != 0; });
        if (flagged) appendLog("实际凸轮仍含交叉标记：" + std::to_string(flagged), "warning");
    }
    if (used_seg != state_.project.segments_num) {
        appendLog(QStringLiteral("导出时已重新计算轮廓，每段采样从 %1 调整为 %2。图中现显示导出所用轮廓。")
                    .arg(state_.project.segments_num).arg(used_seg).toStdString());
        state_.project.segments_num = used_seg;
        state_.forward_result = std::move(exp_fwd);
        state_.has_valid_forward = !state_.forward_result->front_route.empty();
        state_.reverse_stale = true;
        ++state_.reverse_epoch;
        const auto main_path = ai_main_cam_path(state_.project_path);
        std::string reason;
        const bool saved = savePrimaryCam(state_.project, main_path, reason);
        if (main_path.empty()) reason = "工程尚无保存路径";
        state_.dirty = !saved || QFileInfo(QString::fromStdString(state_.project_path)).suffix()
            .compare(QStringLiteral("cam"), Qt::CaseInsensitive) != 0;
        if (!state_.dirty) state_.baseline_project = state_.project;
        appendLog(saved ? "导出采样数已保存至主工程" : "导出采样数未保存：" + reason, saved ? "success" : "warning");
        syncUiFromState();
    }
    if (!qEnvironmentVariableIsSet("CAM_EXPORT_NO_REVEAL") && QGuiApplication::platformName() != QStringLiteral("offscreen")) {
        QDesktopServices::openUrl(QUrl::fromLocalFile(QFileInfo(path).absolutePath()));
    }
}

void MainWindow::onToggleAnimation() {
    if (anim_playing_) {
        stopAnimation();
        return;
    }
    if (state_.view_mode == 1 || state_.ai_running || dragInProgress()) {
        appendLog("动画仅可在空闲的正向计算模式中播放", "warning");
        return;
    }
    if (!state_.forward_result || state_.forward_result->front_route.size() < 2) {
        appendLog("动画：请先生成路线", "warning");
        return;
    }
    setCarReferenceView(false);
    anim_tick_ = 0;
    anim_index_ = 0;
    anim_playing_ = true;
    updateEditingLock();
    anim_btn_->setProperty("state", QStringLiteral("busy"));
    repolish_widget(anim_btn_);
    stop_btn_->setEnabled(true);
    displayAnimationFrame();
    anim_timer_->start();
}

void MainWindow::displayAnimationFrame() {
    track_canvas_->setAnimationPlaying(anim_index_ >= 0);
    track_canvas_->setAnimationIndex(anim_index_);
    steer_plot_->setAnimationIndex(anim_index_);
    cam_profile_->setAnimationIndex(anim_index_);
    if (anim_index_ >= 0 && state_.forward_result) {
        const auto count = state_.forward_result->front_route.size();
        sim_status_label_->setText((anim_playing_
            ? QStringLiteral("动画：%1/%2 帧") : QStringLiteral("动画：停止于 %1/%2 帧"))
            .arg(anim_index_ + 1).arg(count));
        sim_status_label_->show();
    }
}

void MainWindow::stopAnimation() {
    anim_timer_->stop();
    anim_playing_ = false;
    updateEditingLock();
    anim_btn_->setProperty("state", QString());
    repolish_widget(anim_btn_);
    displayAnimationFrame();
}

void MainWindow::resetAnimation() {
    anim_index_ = -1;
    anim_tick_ = 0;
    stopAnimation();
}

void MainWindow::onAnimationTick() {
    if (!anim_playing_) return;
    if (!state_.forward_result || state_.forward_result->front_route.size() < 2) {
        resetAnimation();
        return;
    }
    const int frames = static_cast<int>(state_.forward_result->front_route.size());
    const int ticks = std::min(frames, 300);
    ++anim_tick_;
    anim_index_ = std::clamp(static_cast<int>(std::lround(
        static_cast<double>(frames) * anim_tick_ / ticks)) - 1, 0, frames - 1);
    if (anim_tick_ >= ticks) stopAnimation();
    else displayAnimationFrame();
}

void MainWindow::onHelpClicked() {
    if (auto* open = findChild<QDialog*>(QStringLiteral("HelpDialog"))) {
        open->showNormal();
        open->raise();
        open->activateWindow();
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setObjectName(QStringLiteral("HelpDialog"));
    dialog->setWindowTitle(QStringLiteral("帮助/关于"));
    dialog->setWindowFlag(Qt::WindowContextHelpButtonHint, false);
    dialog->setFixedSize(760, 620);
    auto* layout = new QVBoxLayout(dialog);
    layout->setContentsMargins(10, 10, 10, 10);
    auto* browser = new QTextBrowser(dialog);
    browser->setObjectName(QStringLiteral("HelpText"));
    browser->setProperty("role", QStringLiteral("message"));
    browser->setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 10));
    browser->setFrameShape(QFrame::NoFrame);
    browser->setOpenExternalLinks(true);
    browser->setHtml(QStringLiteral(
        "<b>★ AI 凸轮设计 APP</b><br>版本：v3.2.2"
        "<p>用于工程训练大赛开环打卡赛题的路线设计、凸轮轮廓计算和加工数据导出。"
        "AI 设计根据 12 项评价指标及其权重搜索控制点。</p>"
        "<b>一、使用流程</b><ol><li>创建或导入数据包。</li>"
        "<li>核对小车参数、打卡点与控制点，查看正向计算的路线和凸轮。</li>"
        "<li>设置训练参数和权重，点击“AI设计”。</li>"
        "<li>用动画检查路线和凸轮，用反推仿真检查车辆轨迹。</li>"
        "<li>选定导出格式和类型，点击“导出”。</li></ol>"
        "<b>二、视频教程</b><br>"
        "<a href='https://www.bilibili.com/video/BV1AV4y187QA'>大白话AI</a><br>"
        "<a href='https://www.bilibili.com/video/BV1AW1eYsE3C'>软件使用</a><br>"
        "<a href='https://www.bilibili.com/video/BV1Hm4y187sV'>凸轮设计</a><br>"
        "<a href='https://www.bilibili.com/video/BV1sR4y1J7z7'>凸轮原理</a><br>"
        "<a href='https://www.bilibili.com/video/BV18M41187tx'>AI原理</a><br>"
        "<a href='https://www.bilibili.com/video/BV1fk4y1t7zk'>调车经验</a><br>"
        "<a href='https://www.bilibili.com/video/BV1z54y1T7xC'>调车实战</a>"
        "<p>原版作者及教程作者：野生机设小佬</p>"
        "<b>三、场地与点表</b><p>滚轮缩放，放大后左键拖动平移，双击复位。"
        "左键拖动控制点，Esc 或右键取消。使用“切换数据”切换打卡点与控制点表格。</p>"
        "<b>四、导出类型</b><p>1 打卡点　2 控制点　3 前轮　4 车身　5 主动轮　6 从动轮　"
        "7 传感器　8 前轮转角（毫米、弧度）　9 理论凸轮　10 实际凸轮。</p>"));
    layout->addWidget(browser);
    dialog->move(frameGeometry().center() - dialog->rect().center());
    dialog->show();
}

bool MainWindow::runSmokeCheck(const std::string& path, std::string& out_summary, const std::string& screenshot_path) {
    if (!openProjectFile(path, false)) {
        out_summary = "SMOKE FAIL: openProjectFile failed for " + path;
        return false;
    }
    if (!state_.has_valid_forward || !state_.forward_result.has_value()) {
        out_summary = "SMOKE FAIL: missing forward result";
        return false;
    }

    resize(1820, 980);
    show();
    QApplication::processEvents();

    const QPixmap track_pm = track_canvas_->grab();
    const QPixmap steer_pm = steer_plot_->grab();
    const QPixmap cam_pm = cam_profile_->grab();
    if (track_pm.isNull() || steer_pm.isNull() || cam_pm.isNull()) {
        out_summary = "SMOKE FAIL: widget offscreen render returned null pixmap";
        return false;
    }

    if (!screenshot_path.empty()) {
        const QPixmap full_pm = grab();
        if (!full_pm.save(QString::fromStdString(screenshot_path))) {
            out_summary = "SMOKE FAIL: cannot write screenshot " + screenshot_path;
            return false;
        }
    }

    ReverseAutoDenseResult rev = run_reverse_simulation_auto_dense(
        state_.project, nullptr, nullptr, &(*state_.forward_result));
    if (!rev.ok || !rev.forward_used.has_value()) {
        out_summary = "SMOKE FAIL: reverse simulation failed: " + rev.error_message;
        return false;
    }
    auto [fmax, smax] = compute_reverse_errors(*rev.forward_used, rev.reverse_result);

    const RouteParams params = build_route_params(state_.project);
    auto [exp_fwd, used_seg] = prepare_export_contour(state_.project.control_points, params, 10);
    const auto pts = extract_export_points(exp_fwd, state_.project, 10);
    const std::string scr = format_export_text(pts, 10, "scr_line");
    if (pts.empty() || scr.find("circle") == std::string::npos) {
        out_summary = "SMOKE FAIL: export contour failed";
        return false;
    }

    std::ostringstream oss;
    oss << "SMOKE OK"
        << " | front_route=" << state_.forward_result->front_route.size()
        << " | actual_cam=" << state_.forward_result->actual_cam.size()
        << " | i_needed=" << state_.forward_result->i_needed
        << " | crossings=" << state_.forward_result->crossing_count
        << " | rev_segs=" << rev.used_segments_num
        << " | rev_front_max_mm=" << fmax
        << " | rev_sensor_max_mm=" << smax
        << " | export_pts=" << pts.size()
        << " | export_seg=" << used_seg
        << " | widgets=" << track_pm.width() << "x" << track_pm.height()
        << "+" << steer_pm.width() << "x" << steer_pm.height()
        << "+" << cam_pm.width() << "x" << cam_pm.height();
    out_summary = oss.str();
    hide();
    return true;
}

} // namespace cam::gui
