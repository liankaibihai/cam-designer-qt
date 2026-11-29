#include "core/cam_package.h"
#include "core/project_io.h"
#include "gui/camx_io.h"

#include <QFile>
#include <QTemporaryDir>
#include <matio.h>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void write_file(const QString& path, const QByteArray& data) {
    QFile file(path);
    check(file.open(QIODevice::WriteOnly) && file.write(data) == data.size(), "fixture write");
}

using Mat = std::unique_ptr<mat_t, decltype(&Mat_Close)>;
using Variable = std::unique_ptr<matvar_t, decltype(&Mat_VarFree)>;

matvar_t* number(double x, const char* name = nullptr) {
    size_t dims[] = {1, 1};
    return Mat_VarCreate(name, MAT_C_DOUBLE, MAT_T_DOUBLE, 2, dims, &x, 0);
}
void write_var(mat_t* file, matvar_t* value) {
    Variable v(value, Mat_VarFree);
    check(v && Mat_VarWrite(file, v.get(), MAT_COMPRESSION_NONE) == 0, "fixture variable");
}

void check_mat(const QTemporaryDir& dir, bool native) {
    const auto path = dir.filePath(native ? "native.mat" : "old-qt.mat").toStdString();
    const QString name = QStringLiteral("入口🚗");
    {
        Mat fixture(Mat_CreateVer(path.c_str(), nullptr, MAT_FT_MAT5), Mat_Close);
        check(bool(fixture), "fixture create");
        size_t dims[] = {2, native ? size_t(5) : size_t(3)};
        matvar_t* points = Mat_VarCreate("pathway_points", MAT_C_CELL, MAT_T_CELL, 2, dims, nullptr, 0);
        check(points != nullptr, "fixture cells");
        for (int i = 0; i < 2; ++i) {
            const int start = native ? 2 : 0;
            if (native) Mat_VarSetCell(points, i, number(i + 1));
            Mat_VarSetCell(points, i + start, number(100 + i));
            Mat_VarSetCell(points, i + start + 2, number(200 + i));
            auto utf8 = name.toUtf8();
            size_t dim[] = {1, static_cast<size_t>(native ? name.size() : utf8.size())};
            void* chars = native ? static_cast<void*>(const_cast<QChar*>(name.constData())) : utf8.data();
            Mat_VarSetCell(points, i + start + 4, Mat_VarCreate(nullptr, MAT_C_CHAR,
                           native ? MAT_T_UTF16 : MAT_T_UINT8, 2, dim, chars, 0));
            if (native) Mat_VarSetCell(points, i + 8, number(i == 0));
        }
        write_var(fixture.get(), points);
        write_var(fixture.get(), number(0, "vc_x"));
        write_var(fixture.get(), number(1, "vc_y"));
        write_var(fixture.get(), number(2, "line_num"));
        write_var(fixture.get(), number(1, "ai_score_schema_b2"));
        if (native) {
            write_var(fixture.get(), number(7.25, "index1"));
        } else {
            size_t weight_dims[] = {1, 12};
            double weights[12] = {7.25};
            write_var(fixture.get(), Mat_VarCreate("index", MAT_C_DOUBLE, MAT_T_DOUBLE, 2, weight_dims, weights, 0));
        }
    }
    auto loaded = cam::gui::import_project_unified(path);
    check(loaded.ok && loaded.line_num == 2 && loaded.proj.checkpoints.size() == 2, "MAT import");
    const auto& p = loaded.proj.checkpoints.at(1);
    check(p.name == name.toStdString() && p.x == 101 && p.y == 201 && p.enabled == !native, "MAT fields");
    check(loaded.proj.index_weights[0] == 7.25 && loaded.proj.vc_angle == 90, "MAT parameters");
    const auto output = dir.filePath(QStringLiteral("比赛工程.mat")).toStdString();
    std::string saved, error;
    std::vector<cam::ProjectDiagnostic> diags;
    check(cam::gui::save_project_unified(loaded.proj, output, diags, saved, error, 2), "MAT unified save");
    auto again = cam::gui::import_project_unified(output);
    check(again.ok && again.line_num == 2 && again.proj.checkpoints == loaded.proj.checkpoints, "MAT round trip");
    Mat disk(Mat_Open(output.c_str(), MAT_ACC_RDONLY), Mat_Close);
    check(bool(disk), "MAT output reopen");
    Variable tab(Mat_VarReadInfo(disk.get(), "pathway_points"), Mat_VarFree);
    Variable index(Mat_VarReadInfo(disk.get(), "index1"), Mat_VarFree);
    check(tab && tab->dims[1] == 5 && index, "native MAT schema");
    for (const char* key : {"control_points", "optimal_gradient"}) {
        Variable matrix(Mat_VarRead(disk.get(), key), Mat_VarFree);
        check(matrix && matrix->class_type == MAT_C_DOUBLE && matrix->rank == 2 &&
              matrix->dims[0] == 1 && matrix->dims[1] == 2 && matrix->data, "empty native MAT matrix shape");
        const auto* data = static_cast<const double*>(matrix->data);
        check(data[0] == 0 && data[1] == 0, "empty native MAT matrix contents");
    }
}

void check_mat_numeric_fields(const QTemporaryDir& dir) {
    const auto path = dir.filePath("typed.mat").toStdString();
    {
        Mat file(Mat_CreateVer(path.c_str(), nullptr, MAT_FT_MAT5), Mat_Close);
        check(bool(file), "typed MAT create");
        size_t dims[] = {3, 2};
        double route[] = {0, 100, 200, 0, 0, 0};
        float gradient[] = {1, 2, 3, 4, 5, 6};
        write_var(file.get(), Mat_VarCreate("control_points", MAT_C_DOUBLE, MAT_T_DOUBLE, 2, dims, route, 0));
        write_var(file.get(), Mat_VarCreate("optimal_gradient", MAT_C_SINGLE, MAT_T_SINGLE, 2, dims, gradient, 0));
        write_var(file.get(), number(2.7, "car_type"));
        write_var(file.get(), number(12.8, "train_times"));
        write_var(file.get(), number(2.5, "line_num"));
        write_var(file.get(), number(0.25, "ai_score_schema_b2"));
        write_var(file.get(), number(7.25, "index1"));
    }
    const auto loaded = cam::gui::import_project_unified(path);
    check(loaded.ok && loaded.proj.control_points.size() == 3 && loaded.proj.gradient.empty(),
          "native MAT requires double control and gradient matrices");
    check(loaded.proj.dh == 150 && loaded.proj.i_total == 37.4 && loaded.proj.d == 150 &&
          loaded.forward && loaded.forward->i_needed == 0x1.b2995e7b7b603p-2, "missing MAT vehicle defaults");
    check(loaded.proj.car_type == 2 && loaded.proj.train_times == 12 && loaded.line_num == 3 &&
          loaded.proj.index_weights.front() == 7.25, "native MAT truncation, rounding and B2 flag");
    auto p = loaded.proj;
    p.gradient = {{4, 7}};
    std::string error;
    check(cam::save_mat_project(path, p, loaded.line_num, error), "mismatched MAT gradient save");
    const auto recovered = cam::gui::import_project_unified(path);
    check(recovered.ok && recovered.proj.gradient == p.control_points,
          "native MAT writes controls when gradient and control counts differ");
    p.gradient = {{4, 7}, {5, 8}, {6, 9}};
    check(cam::save_mat_project(path, p, loaded.line_num, error), "matched MAT gradient save");
    const auto matched = cam::gui::import_project_unified(path);
    check(matched.ok && matched.proj.gradient == p.gradient, "native MAT preserves equally sized gradient");
}

void check_contour_inputs(const QTemporaryDir& dir) {
    const auto path = dir.filePath("geometry-input.cam");
    const QByteArray rows = "ai_score_schema=b2\ncontrol,0,0\ncontrol,100,0\ncontrol,200,0\n";
    for (const char* bad : {"control,300\n", "gradient,4\n", "weights,4,7\n", "dh=100mm\n"}) {
        write_file(path, rows + bad);
        const auto loaded = cam::gui::import_project_unified(path.toStdString());
        check(!loaded.ok && !loaded.error_message.empty(), "damaged CAM geometry accepted");
    }
    write_file(path, rows + "weights,-1,1000001,8,5,4,5,5,8,5,10,5,10\n");
    const auto b2 = cam::gui::import_project_unified(path.toStdString());
    check(b2.ok && b2.proj.index_weights == cam::DEFAULT_B2_WEIGHTS, "invalid individual B2 weights");
    std::string error;
    const auto doc = cam::gui::parse_camx_json(R"({
        "vehicle":{"car_type":2.7},"ai":{"train_times":20.0,"bezier_index":4},
        "points":[{"x":11,"y":12,"enabled":false,"weight":8},null],
        "control_points":[[10,20],null,[100,0],[200,0]],
        "optimal_gradient":[[1,2],null,[3,4],[5,6]]})", error);
    check(doc && doc->car_type == 1 && doc->train_times == 500 && doc->bezier_index == 4,
          "CAMX integer and real tokens");
    check(doc->checkpoints.size() == 1 && doc->checkpoints.front().is_active() &&
          doc->checkpoints.front().weight == 8, "CAMX active checkpoint identity");
    check(doc->control_points.size() == 4 && doc->gradient.size() == 4 &&
          doc->control_points[1] == cam::Vec2{} && doc->gradient[1] == cam::Vec2{},
          "missing coordinate pair moved subsequent rows");
}

void check_cam(const QTemporaryDir& dir) {
    // Independent AESGCM/HMAC-SHA256 vector, with a test-only master containing bytes 0..31.
    const auto vector = QByteArray::fromHex(
        "43414d454e43310001000000202122232425262728292a2b2c2d2e2f303132333435363738393a3b26000000"
        "b8c147795ff69a77cb1dc1408867400fb2eb71d1814f365fb10ce2004f0e691f2601cd1ff1c0b77489ba5abe2a06a073a569a60521ef");
    auto file = dir.filePath("sample.cam");
    auto key = dir.filePath("test-key.bin");
    write_file(file, vector);
    QByteArray master(32, '\0');
    for (int i = 0; i < master.size(); ++i) master[i] = static_cast<char>(i);
    write_file(key, master);
    qputenv("CAM_PACKAGE_KEY_FILE", key.toUtf8());
    auto loaded = cam::import_project_from_cam_or_mat(file.toStdString());
    check(loaded.ok && loaded.proj.encrypted_cam_package && loaded.proj.checkpoints.at(0).x == 10, "CAMENC1 vector");
    loaded.proj.checkpoints.front().name = "A,2,10";
    std::string err;
    auto saved = cam::autosave_ai_checkpoint(loaded.proj, 1, dir.path().toStdString(), "竞赛", &err);
    check(!saved.empty(), "CAM checkpoint");
    auto again = cam::import_project_from_cam_or_mat(saved);
    check(again.ok && again.proj.encrypted_cam_package && again.proj.checkpoints == loaded.proj.checkpoints,
          "CAM encryption and comma label round trip");
    auto changed = vector;
    changed.back() ^= 1;
    write_file(file, changed);
    check(!cam::import_project_from_cam_or_mat(file.toStdString()).ok, "bad tag accepted");
    write_file(file, vector);
    master[0] ^= 1;
    write_file(key, master);
    check(!cam::import_project_from_cam_or_mat(file.toStdString()).ok, "wrong key accepted");
    qunsetenv("CAM_PACKAGE_KEY_FILE");
    check(!cam::import_project_from_cam_or_mat(file.toStdString()).ok, "missing key accepted");
    check(cam::autosave_ai_checkpoint(loaded.proj, 2, file.toStdString(), "sample", &err).empty() && !err.empty(),
          "failed checkpoint reported as saved");
}
} // namespace

int main() try {
    QTemporaryDir dir;
    check(dir.isValid(), "temporary directory");
    check_mat(dir, true);
    check_mat(dir, false);
    check_mat_numeric_fields(dir);
    check_cam(dir);
    check_contour_inputs(dir);
    std::cout << "Native and legacy MAT, CAMENC1, and checkpoint failures verified\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
