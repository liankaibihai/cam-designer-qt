#include "gui/camx_io.h"

#include <json/json.h>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QString>

#include <algorithm>
#include <memory>

namespace cam::gui {

namespace {

void read_double(const Json::Value& obj, const char* key, double& dst) {
    if (obj[key].isNumeric()) dst = obj[key].asDouble();
}

void read_int(const Json::Value& obj, const char* key, int& dst) {
    const auto& value = obj[key];
    if ((value.type() == Json::intValue || value.type() == Json::uintValue) && value.isInt())
        dst = value.asInt();
}

std::vector<Vec2> read_pairs(const Json::Value& values) {
    std::vector<Vec2> result;
    if (!values.isArray()) return result;
    result.reserve(values.size());
    for (const auto& pair : values) {
        Vec2 point;
        if (pair.isArray() && pair.size() >= 2) {
            if (pair[0].isNumeric()) point.x = pair[0].asDouble();
            if (pair[1].isNumeric()) point.y = pair[1].asDouble();
        }
        result.push_back(point);
    }
    return result;
}

} // namespace

std::optional<CamProject> parse_camx_json(
    const std::string& json_text,
    std::string& out_error) {
    // CAMX distinguishes an integer token (2) from a real token (2.0).
    Json::CharReaderBuilder builder;
    Json::CharReaderBuilder::strictMode(&builder.settings_);
    builder["rejectDupKeys"] = false;
    const std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    Json::Value root;
    std::string error;
    if (!reader->parse(json_text.data(), json_text.data() + json_text.size(), &root, &error) || !root.isObject()) {
        out_error = "无效的 .camx JSON: " + error;
        return std::nullopt;
    }
    const auto& schema = root["schema"];
    if (schema.isString() && !schema.asString().empty() && schema.asString() != "camx/1") {
        out_error = "不支持的 camx schema: " + schema.asString();
        return std::nullopt;
    }

    CamProject proj;
    proj.schema = "cam-project/v1";
    if (root["app_version"].isString()) proj.app_version = root["app_version"].asString();
    proj.ai_score_schema = "legacy";

    const auto& veh = root["vehicle"];
    if (veh.isObject()) {
        read_int(veh, "car_type", proj.car_type);
        read_double(veh, "dh", proj.dh);
        read_double(veh, "i_total", proj.i_total);
        read_double(veh, "c", proj.c);
        read_double(veh, "r", proj.r);
        read_double(veh, "d", proj.d);
        read_double(veh, "f", proj.f);
        read_double(veh, "xmin", proj.xmin);
        read_double(veh, "xmax", proj.xmax);
        read_double(veh, "ymin", proj.ymin);
        read_double(veh, "ymax", proj.ymax);
        read_double(veh, "driving_x", proj.driving_x);
        read_double(veh, "driving_y", proj.driving_y);
        read_double(veh, "driven_x", proj.driven_x);
        read_double(veh, "driven_y", proj.driven_y);
        read_double(veh, "sensor_x", proj.sensor_x);
        read_double(veh, "sensor_y", proj.sensor_y);
        read_double(veh, "vc_angle", proj.vc_angle);
    }

    const auto& ai = root["ai"];
    if (ai.isObject()) {
        read_int(ai, "train_times", proj.train_times);
        read_int(ai, "control_points_num", proj.control_points_num);
        read_int(ai, "segments_num", proj.segments_num);
        read_int(ai, "bezier_index", proj.bezier_index);
        read_int(ai, "export_type", proj.export_type);
        read_double(ai, "gradient_force", proj.gradient_force);
        read_double(ai, "study_rate", proj.study_rate);
        read_double(ai, "smooth_rate", proj.smooth_rate);
        read_double(ai, "disturb_gap", proj.disturb_gap);
        read_double(ai, "disturb_index", proj.disturb_index);
        if (ai["score_schema"].isString()) proj.ai_score_schema = ai["score_schema"].asString();
        const auto& weights = ai["weights"];
        if (weights.isArray()) {
            for (Json::ArrayIndex i = 0; i < weights.size() && i < proj.index_weights.size(); ++i)
                if (weights[i].isNumeric()) proj.index_weights[i] = weights[i].asDouble();
        }
    }

    const auto& points = root["points"];
    if (points.isArray()) {
        for (const auto& point : points) {
            if (!point.isObject()) continue;
            Checkpoint cp;
            read_double(point, "x", cp.x);
            read_double(point, "y", cp.y);
            if (point["name"].isString()) cp.name = point["name"].asString();
            const bool enabled = !point["enabled"].isBool() || point["enabled"].asBool();
            cp.weight = enabled ? 10 : 0;
            read_int(point, "weight", cp.weight);
            cp.weight = std::clamp(cp.weight, 0, 10);
            cp.enabled = cp.weight > 0;
            cp.order = static_cast<int>(proj.checkpoints.size()) + 1;
            proj.checkpoints.push_back(std::move(cp));
        }
    }
    proj.control_points = read_pairs(root["control_points"]);
    proj.gradient = read_pairs(root["optimal_gradient"]);

    if (proj.ai_score_schema != "b2") {
        proj.index_weights = DEFAULT_B2_WEIGHTS;
        proj.ai_score_schema = "b2";
    }
    return proj;
}

std::string serialize_camx_json(const CamProject& proj) {
    QJsonObject veh;
    veh[QStringLiteral("car_type")] = proj.car_type;
    veh[QStringLiteral("dh")] = proj.dh;
    veh[QStringLiteral("i_total")] = proj.i_total;
    veh[QStringLiteral("c")] = proj.c;
    veh[QStringLiteral("r")] = proj.r;
    veh[QStringLiteral("d")] = proj.d;
    veh[QStringLiteral("f")] = proj.f;
    veh[QStringLiteral("xmin")] = proj.xmin;
    veh[QStringLiteral("xmax")] = proj.xmax;
    veh[QStringLiteral("ymin")] = proj.ymin;
    veh[QStringLiteral("ymax")] = proj.ymax;
    veh[QStringLiteral("driving_x")] = proj.driving_x;
    veh[QStringLiteral("driving_y")] = proj.driving_y;
    veh[QStringLiteral("driven_x")] = proj.driven_x;
    veh[QStringLiteral("driven_y")] = proj.driven_y;
    veh[QStringLiteral("sensor_x")] = proj.sensor_x;
    veh[QStringLiteral("sensor_y")] = proj.sensor_y;
    veh[QStringLiteral("vc_angle")] = proj.vc_angle;

    QJsonArray weights;
    for (double w : proj.index_weights) {
        weights.append(w);
    }

    QJsonObject ai;
    ai[QStringLiteral("train_times")] = proj.train_times;
    ai[QStringLiteral("control_points_num")] = proj.control_points_num;
    ai[QStringLiteral("segments_num")] = proj.segments_num;
    ai[QStringLiteral("bezier_index")] = proj.bezier_index;
    ai[QStringLiteral("gradient_force")] = proj.gradient_force;
    ai[QStringLiteral("study_rate")] = proj.study_rate;
    ai[QStringLiteral("smooth_rate")] = proj.smooth_rate;
    ai[QStringLiteral("disturb_gap")] = proj.disturb_gap;
    ai[QStringLiteral("disturb_index")] = proj.disturb_index;
    ai[QStringLiteral("export_type")] = proj.export_type;
    ai[QStringLiteral("score_schema")] = QString::fromStdString(proj.ai_score_schema.empty() ? "b2" : proj.ai_score_schema);
    ai[QStringLiteral("weights")] = weights;

    QJsonArray points;
    for (const auto& cp : proj.checkpoints) {
        QJsonObject po;
        po[QStringLiteral("x")] = cp.x;
        po[QStringLiteral("y")] = cp.y;
        po[QStringLiteral("name")] = QString::fromStdString(cp.name);
        po[QStringLiteral("enabled")] = cp.enabled;
        po[QStringLiteral("weight")] = cp.weight;
        points.append(po);
    }

    QJsonArray cps;
    for (const auto& pt : proj.control_points) {
        cps.append(QJsonArray{pt.x, pt.y});
    }

    QJsonArray grads;
    for (const auto& g : proj.gradient) {
        grads.append(QJsonArray{g.x, g.y});
    }

    QJsonObject root;
    root[QStringLiteral("schema")] = QStringLiteral("camx/1");
    root[QStringLiteral("app_version")] = QString::fromStdString(proj.app_version.empty() ? "3.2.1" : proj.app_version);
    root[QStringLiteral("vehicle")] = veh;
    root[QStringLiteral("ai")] = ai;
    root[QStringLiteral("points")] = points;
    root[QStringLiteral("control_points")] = cps;
    root[QStringLiteral("optimal_gradient")] = grads;

    return QJsonDocument(root).toJson(QJsonDocument::Indented).toStdString();
}

ImportResult import_project_unified(const std::string& path) {
    const QString qpath = QString::fromStdString(path);
    const QString ext = QFileInfo(qpath).suffix().toLower();
    if (ext == QStringLiteral("camx")) {
        ImportResult out;
        QFile file(qpath);
        if (!file.open(QIODevice::ReadOnly)) {
            out.ok = false;
            out.error_message = "无法打开 .camx 文件: " + path;
            return out;
        }
        std::string err;
        auto parsed = parse_camx_json(file.readAll().toStdString(), err);
        if (!parsed.has_value()) {
            out.ok = false;
            out.error_message = err;
            return out;
        }
        return finalize_imported_project(std::move(*parsed), 1);
    }
    return import_project_from_cam_or_mat(path);
}

bool save_project_unified(
    const CamProject& proj,
    const std::string& path,
    std::vector<ProjectDiagnostic>& out_diagnostics,
    std::string& out_saved_path,
    std::string& out_error,
    int line_num) {
    const QString qpath = QString::fromStdString(path);
    const QString ext = QFileInfo(qpath).suffix().toLower();
    if (ext == QStringLiteral("camx")) {
        out_saved_path = path;
        out_diagnostics = lint_project(proj);
        for (const auto& d : out_diagnostics) {
            if (d.severity == 1) {
                out_error = d.message;
                return false;
            }
        }
        QSaveFile sf(qpath);
        if (!sf.open(QIODevice::WriteOnly)) {
            out_error = "无法写入 .camx 文件: " + path;
            return false;
        }
        const std::string data = serialize_camx_json(proj);
        if (sf.write(data.data(), static_cast<qint64>(data.size())) != static_cast<qint64>(data.size()) || !sf.commit()) {
            out_error = "保存 .camx 文件失败: " + path;
            return false;
        }
        return true;
    }
    if (ext == QStringLiteral("mat")) {
        out_saved_path = path;
        out_diagnostics = lint_project(proj);
        for (const auto& d : out_diagnostics) {
            if (d.severity == 1) {
                out_error = d.message;
                return false;
            }
        }
        return save_mat_project(path, proj, line_num, out_error);
    }
    return save_project_cam(proj, path, out_diagnostics, out_saved_path, out_error);
}

} // namespace cam::gui
