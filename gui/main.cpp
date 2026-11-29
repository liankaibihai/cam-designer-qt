#include "gui/main_window.h"

#include <QApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <iostream>
#include <string>

#ifdef _WIN32
#include <windows.h>
#include <cstdio>
#endif

namespace {

QString newestProject(const QString& root) {
    const QDir base(root);
    const QStringList filters{QStringLiteral("*.cam"), QStringLiteral("*.mat")};
    QFileInfo latest;
    for (const QDir& dir : {base, QDir(base.filePath(QStringLiteral("数据包")))}) {
        const auto files = dir.entryInfoList(filters, QDir::Files, QDir::Name | QDir::IgnoreCase);
        for (const QFileInfo& file : files) {
            const bool prefer_cam = file.suffix().compare(QStringLiteral("cam"), Qt::CaseInsensitive) == 0
                && latest.suffix().compare(QStringLiteral("mat"), Qt::CaseInsensitive) == 0;
            if (latest.filePath().isEmpty() || file.lastModified() > latest.lastModified()
                || (file.lastModified() == latest.lastModified() && prefer_cam)) {
                latest = file;
            }
        }
    }
    return latest.filePath().isEmpty() ? QString{} : latest.absoluteFilePath();
}

} // namespace

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("CamDesignerQt"));
    app.setOrganizationName(QStringLiteral("CamDesigner"));

    bool smoke_mode = false;
    QString input_path;
    QString screenshot_path;
    const QStringList arguments = app.arguments();
    for (qsizetype i = 1; i < arguments.size(); ++i) {
        const QString& arg = arguments.at(i);
        if (arg == QStringLiteral("--smoke")) {
            smoke_mode = true;
            if (i + 1 < arguments.size()) {
                input_path = arguments.at(++i);
            }
        } else if (arg == QStringLiteral("--screenshot")) {
            if (i + 1 < arguments.size()) {
                screenshot_path = arguments.at(++i);
            }
        } else if (input_path.isEmpty()) {
            input_path = arg;
        }
    }

#ifdef _WIN32
    if (smoke_mode && GetStdHandle(STD_OUTPUT_HANDLE) == nullptr && AttachConsole(ATTACH_PARENT_PROCESS)) {
        FILE* fp = nullptr;
        freopen_s(&fp, "CONOUT$", "w", stdout);
        freopen_s(&fp, "CONOUT$", "w", stderr);
    }
#endif

    cam::gui::MainWindow window;

    if (smoke_mode) {
        if (input_path.isEmpty()) {
            std::cerr << "SMOKE FAIL: missing project path after --smoke\n";
            return 1;
        }
        std::string summary;
        const bool ok = window.runSmokeCheck(input_path.toStdString(), summary, screenshot_path.toStdString());
        std::cout << summary << std::endl;
        return ok ? 0 : 1;
    }

    if (input_path.isEmpty()) {
        input_path = newestProject(QDir::currentPath());
        if (input_path.isEmpty() && QDir::current() != QDir(app.applicationDirPath())) {
            input_path = newestProject(app.applicationDirPath());
        }
    }
    if (!input_path.isEmpty()) {
        window.openProjectFile(input_path.toStdString(), false);
    }
    window.show();
    return app.exec();
}
