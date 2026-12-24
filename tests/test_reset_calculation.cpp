#include "core/project_io.h"
#include "gui/main_window.h"

#include <QApplication>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTextEdit>
#include <QThread>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

QByteArray readFile(const QString& path) {
    QFile file(path);
    check(file.open(QIODevice::ReadOnly), "cannot read fixture");
    return file.readAll();
}

void checkControls(const QTableWidget& table, const cam::CamProject& p) {
    check(table.columnCount() == 3 && table.rowCount() == int(p.control_points.size()), "control table size");
    for (int i = 0; i < table.rowCount(); ++i) {
        const auto& point = p.control_points[i];
        check(table.item(i, 1)->text() == QString::number(point.x, 'g', 12) &&
              table.item(i, 2)->text() == QString::number(point.y, 'g', 12), "control coordinates");
    }
}

void testReset() {
    QTemporaryDir dir;
    check(dir.isValid(), "temporary directory");
    const auto path = dir.filePath("reset.cam");
    cam::CamProject p;
    p.checkpoints = {{100, 200}, {800, 350}, {1000, 0, false, 0}, {1500, 300}, {2200, 500}};
    p.i_total = 16;
    p.vc_angle = 10;
    p.control_points_num = 20;
    p.train_times = 2;
    p.segments_num = 50;
    check(cam::create_control_points_from_checkpoints(p).ok, "fixture route");
    p.control_points[9].y += 30;
    p.gradient[9].x = 2;
    QFile file(path);
    const auto bytes = QByteArray::fromStdString(cam::serialize_cam_text(p));
    check(file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(), "fixture write");
    file.close();

    cam::gui::MainWindow window;
    window.show();
    auto button = [&](const char* name) {
        auto* b = window.findChild<QPushButton*>(QLatin1String(name));
        check(b != nullptr, name);
        return b;
    };
    auto* reset = button("Reset_Button");
    auto* table = window.findChild<QTableWidget*>("dataTable");
    auto* status = window.findChild<QLabel*>("simulationStatus");
    auto* metrics = window.findChild<QTextEdit*>("logBox");
    auto* filename = window.findChild<QLineEdit*>("fileName");
    check(table && status && metrics && filename, "missing controls");
    check(window.openProjectFile(path.toStdString(), false), "fixture import");
    button("TogglePoints_Button")->click();
    button("Animation_Button")->click();
    check(!reset->isEnabled(), "reset during playback");
    button("Animation_Button")->click();
    button("Simulat_Button")->click();
    check(!reset->isEnabled(), "reset during reverse");
    button("Simulat_Button")->click();
    check(reset->isEnabled(), "reset disabled after reverse");

    auto train = [&] {
        button("AI_Button")->click();
        check(!reset->isEnabled(), "reset during training");
        QElapsedTimer timer;
        timer.start();
        while (!reset->isEnabled() && timer.elapsed() < 15000) {
            QApplication::processEvents();
            QThread::msleep(2);
        }
        check(reset->isEnabled() && status->isVisible(), "training did not finish");
    };
    train();
    const auto saved = readFile(path);
    const auto trained = cam::parse_cam_text(saved.toStdString());
    const auto summary = status->text();
    const auto kpis = metrics->toPlainText();
    auto fresh = trained;
    check(cam::create_control_points_from_checkpoints(fresh).ok, "create reference");
    check(fresh.control_points != trained.control_points, "fixture must differ from initial route");
    filename->clear(); // Calculations must not depend on an output filename.
    reset->click();
    checkControls(*table, fresh);
    check(status->isHidden() && metrics->toPlainText().contains("0.000 sec"), "stale training summary");
    check(window.windowTitle().endsWith('*') && filename->text().isEmpty(), "project identity");
    reset->click();
    check(readFile(path) == saved, "reset overwrote the trained project");
    check(QMetaObject::invokeMethod(&window, "onUndo"), "undo missing");
    checkControls(*table, trained);
    check(status->text() == summary && metrics->toPlainText() == kpis, "undo did not restore training");
    check(!window.windowTitle().endsWith('*'), "undo dirty flag");
    reset->click();
    train();
    const auto retrained = cam::parse_cam_text(readFile(path).toStdString());
    check(retrained.i_total == p.i_total && retrained.vc_angle == p.vc_angle, "vehicle parameters");
    check(retrained.checkpoints == p.checkpoints, "checkpoint positions or weights");
    check(retrained.train_times == p.train_times && retrained.index_weights == p.index_weights,
          "training settings");

    // A manually edited curve can still be valid with too few targets to rebuild.
    p.checkpoints.resize(2);
    const auto incomplete = QByteArray::fromStdString(cam::serialize_cam_text(p));
    check(file.open(QIODevice::WriteOnly) && file.write(incomplete) == incomplete.size(), "incomplete fixture");
    file.close();
    check(window.openProjectFile(path.toStdString(), false), "import manual route");
    reset->click();
    checkControls(*table, p);
    check(!window.windowTitle().endsWith('*') && readFile(path) == incomplete, "failed reset mutated project");
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    try {
        testReset();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
