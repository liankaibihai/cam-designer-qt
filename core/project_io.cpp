#include "core/project_io.h"
#include "core/cam_package.h"
#include "core/forward_scoring.h"

#include <QSaveFile>
#include <QString>
#include <QTemporaryFile>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>

#if CAM_HAS_MATIO
#include <matio.h>
#endif

namespace cam {
namespace {

std::string trim_copy(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) {
        ++b;
    }
    size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) {
        --e;
    }
    return s.substr(b, e - b);
}

std::vector<std::string> split_char(const std::string& s, char delim) {
    std::vector<std::string> out;
    size_t start = 0;
    while (true) {
        size_t pos = s.find(delim, start);
        if (pos == std::string::npos) {
            out.push_back(s.substr(start));
            break;
        }
        out.push_back(s.substr(start, pos - start));
        start = pos + 1;
    }
    return out;
}

std::string fmt_double(double v) {
    if (!std::isfinite(v)) {
        v = 0.0;
    }
    if (v == 0.0) {
        v = 0.0; // avoid "-0"
    }
    std::ostringstream oss;
    oss << std::setprecision(17) << v;
    return oss.str();
}

std::filesystem::path path_from_utf8(const std::string& utf8) {
    return std::filesystem::path(reinterpret_cast<const char8_t*>(utf8.c_str()));
}

std::string path_to_utf8(const std::filesystem::path& p) {
    const std::u8string u8 = p.u8string();
    return std::string(reinterpret_cast<const char*>(u8.data()), u8.size());
}

bool read_utf8_file(const std::string& path, std::string& out_text, std::string& out_error) {
    std::ifstream ifs(path_from_utf8(path), std::ios::binary);
    if (!ifs) {
        out_error = "无法打开文件: " + path;
        return false;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out_text = oss.str();
    if (out_text.size() >= 3 &&
        static_cast<unsigned char>(out_text[0]) == 0xEF &&
        static_cast<unsigned char>(out_text[1]) == 0xBB &&
        static_cast<unsigned char>(out_text[2]) == 0xBF) {
        out_text.erase(0, 3);
    }
    return true;
}

bool write_cam_file(const CamProject& proj, const std::string& path, std::string& out_error) {
    std::string bytes;
    if (!encode_cam_file(proj, bytes, out_error)) return false;
    QSaveFile target(QString::fromStdString(path));
    const auto size = static_cast<qint64>(bytes.size());
    if (!target.open(QIODevice::WriteOnly) || target.write(bytes.data(), size) != size || !target.commit()) {
        out_error = "写入文件失败: " + path + " (" + target.errorString().toStdString() + ")";
        return false;
    }
    return true;
}

#if CAM_HAS_MATIO
using MatVariable = std::unique_ptr<matvar_t, decltype(&Mat_VarFree)>;

bool read_mat_scalar(mat_t* mat, const char* name, double& out_val, double invalid_value = 0.0) {
    MatVariable var(Mat_VarRead(mat, name), Mat_VarFree);
    if (!var) return false;
    out_val = var->class_type == MAT_C_DOUBLE && !var->isComplex && var->data && var->nbytes >= sizeof(double)
        ? *static_cast<const double*>(var->data) : invalid_value;
    return true;
}

void read_mat_integer(mat_t* mat, const char* name, int& out_val) {
    double value = out_val;
    if (!read_mat_scalar(mat, name, value, out_val)) return;
    const double truncated = std::trunc(value);
    // CVTTSD2SI returns INT_MIN for NaN and values outside the signed 32-bit range.
    constexpr int min = std::numeric_limits<int>::min();
    constexpr int max = std::numeric_limits<int>::max();
    out_val = truncated >= min && truncated <= max ? static_cast<int>(truncated) : min;
}

double read_mat_numeric_scalar(mat_t* mat, const char* name, double fallback) {
    MatVariable var(Mat_VarRead(mat, name), Mat_VarFree);
    if (!var || var->isComplex || !var->data || var->nbytes == 0) return fallback;
    // FUN_140101ec0 accepts all real numeric classes for line_num and ai_score_schema_b2.
    switch (var->class_type) {
    case MAT_C_DOUBLE: return *static_cast<const double*>(var->data);
    case MAT_C_SINGLE: return *static_cast<const float*>(var->data);
    case MAT_C_INT8: return *static_cast<const int8_t*>(var->data);
    case MAT_C_UINT8: return *static_cast<const uint8_t*>(var->data);
    case MAT_C_INT16: return *static_cast<const int16_t*>(var->data);
    case MAT_C_UINT16: return *static_cast<const uint16_t*>(var->data);
    case MAT_C_INT32: return *static_cast<const int32_t*>(var->data);
    case MAT_C_UINT32: return *static_cast<const uint32_t*>(var->data);
    case MAT_C_INT64: return static_cast<double>(*static_cast<const int64_t*>(var->data));
    case MAT_C_UINT64: return static_cast<double>(*static_cast<const uint64_t*>(var->data));
    default: return fallback;
    }
}

std::string matvar_to_string(const matvar_t* var) {
    if (!var || !var->data) {
        return "";
    }
    size_t n = 1;
    for (int i = 0; i < var->rank; ++i) {
        n *= var->dims[i];
    }
    if (n == 0) {
        return "";
    }
    if (var->class_type == MAT_C_CHAR) {
        if (var->data_type == MAT_T_UINT8 || var->data_type == MAT_T_UTF8 || var->data_type == MAT_T_INT8) {
            const auto* p = static_cast<const char*>(var->data);
            return std::string(p, strnlen(p, n));
        }
        if (var->data_type == MAT_T_UINT16 || var->data_type == MAT_T_UTF16) {
            const auto* p = static_cast<const char16_t*>(var->data);
            return QString::fromUtf16(p, std::find(p, p + n, u'\0') - p).toStdString();
        }
    }
    return "";
}

bool read_mat_string(mat_t* mat, const char* name, std::string& out_s) {
    matvar_t* var = Mat_VarRead(mat, name);
    if (!var) {
        return false;
    }
    out_s = matvar_to_string(var);
    Mat_VarFree(var);
    return !out_s.empty();
}

std::vector<double> read_mat_doubles(matvar_t* var) {
    std::vector<double> vals;
    if (!var || !var->data || var->isComplex) {
        return vals;
    }
    size_t n = 1;
    for (int i = 0; i < var->rank; ++i) {
        n *= var->dims[i];
    }
    if (var->class_type == MAT_C_DOUBLE) {
        const auto* p = static_cast<const double*>(var->data);
        vals.assign(p, p + n);
    } else if (var->class_type == MAT_C_SINGLE) {
        const auto* p = static_cast<const float*>(var->data);
        vals.assign(p, p + n);
    } else if (var->class_type == MAT_C_INT32) {
        const auto* p = static_cast<const int32_t*>(var->data);
        vals.assign(p, p + n);
    }
    return vals;
}

std::vector<Vec2> read_mat_vec2_nx2(mat_t* mat, const char* name) {
    std::vector<Vec2> out;
    MatVariable var(Mat_VarRead(mat, name), Mat_VarFree);
    if (!var || var->class_type != MAT_C_DOUBLE || var->isComplex || !var->data ||
        var->rank != 2 || !var->dims || var->dims[1] < 2) return out;
    const size_t rows = var->dims[0];
    if (rows > var->nbytes / (2 * sizeof(double))) return out;
    const auto* vals = static_cast<const double*>(var->data);
    out.reserve(rows);
    for (size_t i = 0; i < rows; ++i) {
        out.emplace_back(vals[i], vals[rows + i]);
    }
    return out;
}

bool write_mat_scalar(mat_t* mat, const char* name, double val) {
    size_t dims[2] = {1, 1};
    matvar_t* var = Mat_VarCreate(name, MAT_C_DOUBLE, MAT_T_DOUBLE, 2, dims, &val, 0);
    if (!var) return false;
    int rc = Mat_VarWrite(mat, var, MAT_COMPRESSION_NONE);
    Mat_VarFree(var);
    return rc == 0;
}

bool write_mat_string(mat_t* mat, const char* name, const std::string& text) {
    size_t dims[2] = {1, text.size()};
    matvar_t* var = Mat_VarCreate(
        name, MAT_C_CHAR, MAT_T_UINT8, 2, dims,
        text.empty() ? nullptr : const_cast<char*>(text.data()), 0);
    if (!var) return false;
    int rc = Mat_VarWrite(mat, var, MAT_COMPRESSION_NONE);
    Mat_VarFree(var);
    return rc == 0;
}

bool write_mat_vec2_nx2(mat_t* mat, const char* name, const std::vector<Vec2>& pts) {
    const size_t rows = std::max<size_t>(1, pts.size());
    std::vector<double> col_major(rows * 2, 0.0);
    for (size_t i = 0; i < pts.size(); ++i) {
        col_major[i] = pts[i].x;
        col_major[rows + i] = pts[i].y;
    }
    size_t dims[2] = {rows, 2};
    matvar_t* var = Mat_VarCreate(
        name, MAT_C_DOUBLE, MAT_T_DOUBLE, 2, dims,
        col_major.data(), 0);
    if (!var) return false;
    int rc = Mat_VarWrite(mat, var, MAT_COMPRESSION_NONE);
    Mat_VarFree(var);
    return rc == 0;
}
#endif

} // namespace

CamProject parse_cam_text(const std::string& text) {
    CamProject proj;
    proj.schema = "cam-project/v0";
    proj.app_version = "3.2.1";
    proj.ai_score_schema = "legacy"; // matches FUN_1400b5300 initial state before EOF migration

    std::istringstream iss(text);
    std::string raw_line;
    size_t line_number = 0;
    auto invalid = [&] { return std::runtime_error("无效的 CAM 数据，第 " + std::to_string(line_number) + " 行：" + raw_line); };
    auto number = [&](const std::string& token) {
        const std::string field = trim_copy(token);
        size_t used = 0;
        double value;
        try {
            value = std::stod(field, &used);
        } catch (const std::logic_error&) {
            throw invalid();
        }
        if (used != field.size()) throw invalid();
        return value;
    };
    auto integer = [&](const std::string& field) {
        const double value = std::trunc(number(field));
        if (!std::isfinite(value) || value < std::numeric_limits<int>::min() ||
            value > std::numeric_limits<int>::max()) throw invalid();
        return static_cast<int>(value);
    };
    while (std::getline(iss, raw_line)) {
        ++line_number;
        std::string line = trim_copy(raw_line);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (line.rfind("point,", 0) == 0) {
            auto cols = split_char(line, ',');
            if (cols.size() < 5) {
                throw std::runtime_error("invalid point row: " + line);
            }
            Checkpoint cp;
            cp.x = number(cols[1]);
            cp.y = number(cols[2]);
            const size_t last = cols.size() - 1;
            const auto penultimate = trim_copy(cols[last - 1]);
            char* end = nullptr;
            std::strtod(penultimate.c_str(), &end);
            const bool has_order = last >= 5 && end != penultimate.c_str() && *end == '\0';
            const size_t weight_col = has_order ? last - 1 : last;
            cp.name = cols[3];
            for (size_t j = 4; j < weight_col; ++j) cp.name += "," + cols[j];
            const int raw_w = integer(cols[weight_col]);
            if (proj.schema == "cam-project/v1") {
                cp.weight = std::clamp(raw_w, 0, 10);
                cp.enabled = raw_w > 0;
            } else {
                if (raw_w == 0) {
                    cp.weight = 0;
                    cp.enabled = false;
                } else {
                    cp.weight = 10;
                    cp.enabled = true;
                }
            }
            if (has_order && !trim_copy(cols[last]).empty()) {
                cp.order = integer(cols[last]);
            } else {
                cp.order = static_cast<int>(proj.checkpoints.size()) + 1;
            }
            proj.checkpoints.push_back(std::move(cp));
        } else if (line.rfind("control,", 0) == 0) {
            auto cols = split_char(line, ',');
            if (cols.size() < 3) throw invalid();
            proj.control_points.emplace_back(number(cols[1]), number(cols[2]));
        } else if (line.rfind("gradient,", 0) == 0) {
            auto cols = split_char(line, ',');
            if (cols.size() < 3) throw invalid();
            proj.gradient.emplace_back(number(cols[1]), number(cols[2]));
        } else if (line.rfind("weights,", 0) == 0) {
            auto cols = split_char(line, ',');
            if (cols.size() != 1 + proj.index_weights.size()) throw invalid();
            for (size_t idx = 1; idx < cols.size(); ++idx) {
                proj.index_weights[idx - 1] = number(cols[idx]);
            }
        } else if (auto eq = line.find('='); eq != std::string::npos) {
            std::string k = trim_copy(line.substr(0, eq));
            std::string v = trim_copy(line.substr(eq + 1));
            if (k == "schema") proj.schema = v;
            else if (k == "app_version" || k == "version") proj.app_version = v;
            else if (k == "ai_score_schema") proj.ai_score_schema = v;
            else if (k == "package_id") proj.package_id = v;
            else if (k == "saved_at_utc") proj.saved_at_utc = std::stoll(v);
            else if (k == "last_seen_utc") proj.last_seen_utc = std::stoll(v);
            else if (k == "car_type") proj.car_type = integer(v);
            else if (k == "train_times") proj.train_times = integer(v);
            else if (k == "control_points_num") proj.control_points_num = integer(v);
            else if (k == "segments_num") proj.segments_num = integer(v);
            else if (k == "bezier_index") proj.bezier_index = integer(v);
            else if (k == "export_type") proj.export_type = integer(v);
            else if (k == "dh") proj.dh = number(v);
            else if (k == "i_total") proj.i_total = number(v);
            else if (k == "c") proj.c = number(v);
            else if (k == "r") proj.r = number(v);
            else if (k == "d") proj.d = number(v);
            else if (k == "f") proj.f = number(v);
            else if (k == "xmin") proj.xmin = number(v);
            else if (k == "xmax") proj.xmax = number(v);
            else if (k == "ymin") proj.ymin = number(v);
            else if (k == "ymax") proj.ymax = number(v);
            else if (k == "driving_x") proj.driving_x = number(v);
            else if (k == "driving_y") proj.driving_y = number(v);
            else if (k == "driven_x") proj.driven_x = number(v);
            else if (k == "driven_y") proj.driven_y = number(v);
            else if (k == "sensor_x") proj.sensor_x = number(v);
            else if (k == "sensor_y") proj.sensor_y = number(v);
            else if (k == "vc_angle") proj.vc_angle = number(v);
            else if (k == "gradient_force") proj.gradient_force = number(v);
            else if (k == "study_rate") proj.study_rate = number(v);
            else if (k == "smooth_rate") proj.smooth_rate = number(v);
            else if (k == "disturb_gap") proj.disturb_gap = number(v);
            else if (k == "disturb_index") proj.disturb_index = number(v);
        }
    }

    if (proj.ai_score_schema != "b2") {
        proj.index_weights = DEFAULT_B2_WEIGHTS;
        proj.ai_score_schema = "b2";
    }
    return proj;
}

std::string serialize_cam_text(const CamProject& proj, std::optional<int64_t> now_utc) {
    const int64_t ts = now_utc.has_value()
        ? *now_utc
        : std::chrono::duration_cast<std::chrono::seconds>(
              std::chrono::system_clock::now().time_since_epoch())
              .count();
    const int64_t saved_ts = proj.saved_at_utc > 0 ? proj.saved_at_utc : ts;
    const int64_t last_seen = proj.last_seen_utc > 0 ? proj.last_seen_utc : ts;

    std::ostringstream out;
    out << "schema=cam-project/v1\n";
    out << "app_version=" << (proj.app_version.empty() ? "3.2.1" : proj.app_version) << "\n";
    out << "car_type=" << proj.car_type << "\n";
    out << "dh=" << fmt_double(proj.dh) << "\n";
    out << "i_total=" << fmt_double(proj.i_total) << "\n";
    out << "c=" << fmt_double(proj.c) << "\n";
    out << "r=" << fmt_double(proj.r) << "\n";
    out << "d=" << fmt_double(proj.d) << "\n";
    out << "f=" << fmt_double(proj.f) << "\n";
    out << "xmin=" << fmt_double(proj.xmin) << "\n";
    out << "xmax=" << fmt_double(proj.xmax) << "\n";
    out << "ymin=" << fmt_double(proj.ymin) << "\n";
    out << "ymax=" << fmt_double(proj.ymax) << "\n";
    out << "driving_x=" << fmt_double(proj.driving_x) << "\n";
    out << "driving_y=" << fmt_double(proj.driving_y) << "\n";
    out << "driven_x=" << fmt_double(proj.driven_x) << "\n";
    out << "driven_y=" << fmt_double(proj.driven_y) << "\n";
    out << "sensor_x=" << fmt_double(proj.sensor_x) << "\n";
    out << "sensor_y=" << fmt_double(proj.sensor_y) << "\n";
    out << "vc_angle=" << fmt_double(proj.vc_angle) << "\n";
    out << "train_times=" << proj.train_times << "\n";
    out << "control_points_num=" << proj.control_points_num << "\n";
    out << "segments_num=" << proj.segments_num << "\n";
    out << "bezier_index=" << proj.bezier_index << "\n";
    out << "gradient_force=" << fmt_double(proj.gradient_force) << "\n";
    out << "study_rate=" << fmt_double(proj.study_rate) << "\n";
    out << "smooth_rate=" << fmt_double(proj.smooth_rate) << "\n";
    out << "disturb_gap=" << fmt_double(proj.disturb_gap) << "\n";
    out << "disturb_index=" << fmt_double(proj.disturb_index) << "\n";
    out << "export_type=" << proj.export_type << "\n";
    out << "ai_score_schema=" << (proj.ai_score_schema.empty() ? "b2" : proj.ai_score_schema) << "\n";
    out << "saved_at_utc=" << saved_ts << "\n";
    out << "last_seen_utc=" << last_seen << "\n";
    if (!proj.package_id.empty()) {
        out << "package_id=" << proj.package_id << "\n";
    }

    out << "weights";
    for (int i = 0; i < 12; ++i) {
        out << "," << fmt_double(proj.index_weights[static_cast<size_t>(i)]);
    }
    out << "\n";

    for (size_t i = 0; i < proj.checkpoints.size(); ++i) {
        const auto& cp = proj.checkpoints[i];
        const int w_out = cp.enabled ? std::max(0, cp.weight) : 0;
        out << "point," << fmt_double(cp.x) << "," << fmt_double(cp.y) << ","
            << cp.name << "," << w_out;
        // The trailing order disambiguates labels ending in comma-separated numbers.
        if (cp.name.find(',') != std::string::npos)
            out << "," << (cp.order > 0 ? cp.order : static_cast<int>(i + 1));
        out << "\n";
    }
    for (const auto& pt : proj.control_points) {
        out << "control," << fmt_double(pt.x) << "," << fmt_double(pt.y) << "\n";
    }
    for (const auto& g : proj.gradient) {
        out << "gradient," << fmt_double(g.x) << "," << fmt_double(g.y) << "\n";
    }
    return out.str();
}

std::string check_initial_body_offset_consistency(
    const CamProject& proj,
    const ForwardResult& fwd) {
    if (fwd.front_route.empty() || fwd.driving_wheel.empty() ||
        fwd.driven_wheel.empty() || fwd.sensor_path.empty()) {
        return "";
    }
    const double rad = proj.vc_angle * (kPi / 180.0);
    const double ca = std::cos(rad);
    const double sa = std::sin(rad);

    auto body_to_world = [ca, sa](double bx, double by) -> Vec2 {
        return Vec2{sa * bx + ca * by, -ca * bx + sa * by};
    };

    const Vec2 fp0 = fwd.front_route[0];
    struct CheckItem {
        const char* label;
        Vec2 actual;
        Vec2 expected;
    };
    const CheckItem checks[3] = {
        {"driving", fwd.driving_wheel[0] - fp0, body_to_world(proj.driving_x, proj.driving_y)},
        {"driven", fwd.driven_wheel[0] - fp0, body_to_world(proj.driven_x, proj.driven_y)},
        {"sensor", fwd.sensor_path[0] - fp0, body_to_world(proj.sensor_x, proj.sensor_y)},
    };

    std::ostringstream oss;
    bool first = true;
    for (const auto& item : checks) {
        const double err = (item.actual - item.expected).norm();
        if (err > 1e-3) {
            if (!first) oss << "; ";
            first = false;
            oss << item.label << "(err=" << std::fixed << std::setprecision(3) << err << "mm)";
        }
    }
    return oss.str();
}

std::optional<CamProject> load_mat_project(
    const std::string& path,
    int& out_line_num,
    std::string& out_error) {
    out_line_num = 1;
#if !CAM_HAS_MATIO
    (void)path;
    out_error = "当前构建未启用 libmatio，无法读取 .mat 文件";
    return std::nullopt;
#else
    mat_t* mat = Mat_Open(path.c_str(), MAT_ACC_RDONLY);
    if (!mat) {
        out_error = "无法打开 MATLAB .mat 文件: " + path;
        return std::nullopt;
    }

    CamProject proj;
    proj.schema = "cam-project/v1";
    proj.ai_score_schema = "legacy";

    std::string ver;
    if (read_mat_string(mat, "version", ver)) {
        proj.app_version = ver;
    }

    read_mat_integer(mat, "car_type", proj.car_type);
    read_mat_scalar(mat, "dh", proj.dh);
    read_mat_scalar(mat, "i_total", proj.i_total);
    read_mat_scalar(mat, "c", proj.c);
    read_mat_scalar(mat, "r", proj.r);
    read_mat_scalar(mat, "d", proj.d);
    read_mat_scalar(mat, "f", proj.f);
    read_mat_scalar(mat, "xmin", proj.xmin);
    read_mat_scalar(mat, "xmax", proj.xmax);
    read_mat_scalar(mat, "ymin", proj.ymin);
    read_mat_scalar(mat, "ymax", proj.ymax);
    read_mat_scalar(mat, "driving_x", proj.driving_x);
    read_mat_scalar(mat, "driving_y", proj.driving_y);
    read_mat_scalar(mat, "driven_x", proj.driven_x);
    read_mat_scalar(mat, "driven_y", proj.driven_y);
    read_mat_scalar(mat, "sensor_x", proj.sensor_x);
    read_mat_scalar(mat, "sensor_y", proj.sensor_y);
    if (!read_mat_scalar(mat, "vc_angle", proj.vc_angle)) {
        double x = 0.0, y = 0.0;
        if (!read_mat_scalar(mat, "vc_x", x)) read_mat_scalar(mat, "vc_vec_x", x);
        if (!read_mat_scalar(mat, "vc_y", y)) read_mat_scalar(mat, "vc_vec_y", y);
        proj.vc_angle = std::atan2(y, x) * 180.0 / kPi;
    }
    read_mat_integer(mat, "train_times", proj.train_times);
    read_mat_integer(mat, "control_points_num", proj.control_points_num);
    read_mat_integer(mat, "segments_num", proj.segments_num);
    read_mat_integer(mat, "bezier_index", proj.bezier_index);
    read_mat_scalar(mat, "gradient_force", proj.gradient_force);
    read_mat_scalar(mat, "study_rate", proj.study_rate);
    read_mat_scalar(mat, "smooth_rate", proj.smooth_rate);
    read_mat_scalar(mat, "disturb_gap", proj.disturb_gap);
    read_mat_scalar(mat, "disturb_index", proj.disturb_index);
    read_mat_integer(mat, "export_type", proj.export_type);
    const double line_num = read_mat_numeric_scalar(mat, "line_num", 1.0);
    if (std::isfinite(line_num)) {
        out_line_num = static_cast<int>(std::clamp(std::round(line_num), 1.0, 1000000.0));
    }

    if (read_mat_numeric_scalar(mat, "ai_score_schema_b2", 0.0) != 0.0) {
        proj.ai_score_schema = "b2";
    }
    if (matvar_t* idx_var = Mat_VarRead(mat, "index")) {
        auto vals = read_mat_doubles(idx_var);
        for (size_t i = 0; i < 12 && i < vals.size(); ++i) {
            proj.index_weights[i] = vals[i];
        }
        Mat_VarFree(idx_var);
    }
    for (size_t i = 0; i < proj.index_weights.size(); ++i) {
        const auto name = "index" + std::to_string(i + 1);
        read_mat_scalar(mat, name.c_str(), proj.index_weights[i], proj.index_weights[i]);
    }
    if (proj.ai_score_schema != "b2") {
        proj.index_weights = DEFAULT_B2_WEIGHTS;
        proj.ai_score_schema = "b2";
    }

    proj.control_points = read_mat_vec2_nx2(mat, "control_points");
    proj.gradient = read_mat_vec2_nx2(mat, "optimal_gradient");

    if (matvar_t* pp_var = Mat_VarRead(mat, "pathway_points")) {
        if (pp_var->rank == 2 && pp_var->dims && pp_var->dims[0] > 0) {
            const size_t rows = pp_var->dims[0];
            const size_t cols = pp_var->dims[1];
            if (pp_var->class_type == MAT_C_CELL && cols >= 2) {
                for (size_t i = 0; i < rows; ++i) {
                    auto cell = [&](size_t col) {
                        return col < cols ? Mat_VarGetCell(pp_var, static_cast<int>(i + col * rows)) : nullptr;
                    };
                    // Older Qt files stored x,y,label. Three numeric cells belong to the native ordinal,x,y layout.
                    matvar_t* third = cell(2);
                    const size_t x_col = cols >= 4 || (third && third->class_type != MAT_C_CHAR) ? 1 : 0;
                    auto vx = read_mat_doubles(cell(x_col));
                    auto vy = read_mat_doubles(cell(x_col + 1));
                    if (!vx.empty() && !vy.empty()) {
                        Checkpoint cp;
                        cp.x = vx[0];
                        cp.y = vy[0];
                        cp.name = matvar_to_string(cell(x_col + 2));
                        auto enabled = read_mat_doubles(cell(4));
                        cp.enabled = enabled.empty() || enabled[0] != 0;
                        cp.weight = cp.enabled ? 10 : 0;
                        cp.order = static_cast<int>(proj.checkpoints.size()) + 1;
                        proj.checkpoints.push_back(std::move(cp));
                    }
                }
            } else if (cols >= 2) {
                auto vals = read_mat_doubles(pp_var);
                if (vals.size() >= rows * 2) {
                    for (size_t i = 0; i < rows; ++i) {
                        Checkpoint cp;
                        cp.x = vals[i];
                        cp.y = vals[rows + i];
                        cp.weight = 10;
                        cp.enabled = true;
                        cp.order = static_cast<int>(proj.checkpoints.size()) + 1;
                        proj.checkpoints.push_back(std::move(cp));
                    }
                }
            }
        }
        Mat_VarFree(pp_var);
    }
    if (matvar_t* weights = Mat_VarRead(mat, "point_weights")) {
        if (weights->rank == 2 && weights->dims && weights->dims[0] == proj.checkpoints.size()) {
            auto values = read_mat_doubles(weights);
            if (values.size() >= proj.checkpoints.size()) {
                for (size_t i = 0; i < proj.checkpoints.size(); ++i) {
                    if (!std::isfinite(values[i])) continue;
                    auto& cp = proj.checkpoints[i];
                    cp.weight = static_cast<int>(std::lround(std::clamp(values[i], 0.0, 10.0)));
                    cp.enabled = cp.weight > 0;
                }
            }
        }
        Mat_VarFree(weights);
    }

    Mat_Close(mat);
    return proj;
#endif
}

bool save_mat_project(
    const std::string& path,
    const CamProject& proj,
    int line_num,
    std::string& out_error) {
#if !CAM_HAS_MATIO
    (void)path;
    (void)proj;
    (void)line_num;
    out_error = "当前构建未启用 libmatio，无法导出 .mat 文件";
    return false;
#else
    QTemporaryFile staged;
    if (!staged.open()) {
        out_error = staged.errorString().toStdString();
        return false;
    }
    staged.close();
    mat_t* mat = Mat_CreateVer(staged.fileName().toUtf8().constData(), "CamDesignerQt MATLAB v5", MAT_FT_MAT5);
    if (!mat) {
        out_error = "无法创建 .mat 文件: " + path;
        return false;
    }

    const double rad = proj.vc_angle * (kPi / 180.0);
    bool ok = true;
    ok = ok && write_mat_string(mat, "version", proj.app_version.empty() ? "3.2.1" : proj.app_version);
    ok = ok && write_mat_string(mat, "file_format", "cam_export");
    ok = ok && write_mat_scalar(mat, "car_type", static_cast<double>(proj.car_type));
    ok = ok && write_mat_scalar(mat, "dh", proj.dh);
    ok = ok && write_mat_scalar(mat, "i_total", proj.i_total);
    ok = ok && write_mat_scalar(mat, "c", proj.c);
    ok = ok && write_mat_scalar(mat, "r", proj.r);
    ok = ok && write_mat_scalar(mat, "d", proj.d);
    ok = ok && write_mat_scalar(mat, "f", proj.f);
    ok = ok && write_mat_scalar(mat, "xmin", proj.xmin);
    ok = ok && write_mat_scalar(mat, "xmax", proj.xmax);
    ok = ok && write_mat_scalar(mat, "ymin", proj.ymin);
    ok = ok && write_mat_scalar(mat, "ymax", proj.ymax);
    ok = ok && write_mat_scalar(mat, "driving_x", proj.driving_x);
    ok = ok && write_mat_scalar(mat, "driving_y", proj.driving_y);
    ok = ok && write_mat_scalar(mat, "driven_x", proj.driven_x);
    ok = ok && write_mat_scalar(mat, "driven_y", proj.driven_y);
    ok = ok && write_mat_scalar(mat, "sensor_x", proj.sensor_x);
    ok = ok && write_mat_scalar(mat, "sensor_y", proj.sensor_y);
    ok = ok && write_mat_scalar(mat, "vc_angle", proj.vc_angle);
    ok = ok && write_mat_scalar(mat, "vc_x", std::cos(rad));
    ok = ok && write_mat_scalar(mat, "vc_y", std::sin(rad));
    ok = ok && write_mat_scalar(mat, "train_times", static_cast<double>(proj.train_times));
    ok = ok && write_mat_scalar(mat, "control_points_num", static_cast<double>(proj.control_points_num));
    ok = ok && write_mat_scalar(mat, "segments_num", static_cast<double>(proj.segments_num));
    ok = ok && write_mat_scalar(mat, "bezier_index", static_cast<double>(proj.bezier_index));
    ok = ok && write_mat_scalar(mat, "gradient_force", proj.gradient_force);
    ok = ok && write_mat_scalar(mat, "study_rate", proj.study_rate);
    ok = ok && write_mat_scalar(mat, "smooth_rate", proj.smooth_rate);
    ok = ok && write_mat_scalar(mat, "disturb_gap", proj.disturb_gap);
    ok = ok && write_mat_scalar(mat, "disturb_index", proj.disturb_index);
    ok = ok && write_mat_scalar(mat, "export_type", static_cast<double>(proj.export_type));
    ok = ok && write_mat_scalar(mat, "ai_score_schema_b2", 1.0);
    ok = ok && write_mat_scalar(mat, "line_num", static_cast<double>(std::max(1, line_num)));

    for (size_t i = 0; i < proj.index_weights.size(); ++i) {
        const auto name = "index" + std::to_string(i + 1);
        ok = ok && write_mat_scalar(mat, name.c_str(), proj.index_weights[i]);
    }

    ok = ok && write_mat_vec2_nx2(mat, "control_points", proj.control_points);
    ok = ok && write_mat_vec2_nx2(mat, "optimal_gradient",
        proj.gradient.size() == proj.control_points.size() ? proj.gradient : proj.control_points);

    {
        const size_t m = proj.checkpoints.size();
        std::vector<double> pw(m, 0.0);
        for (size_t i = 0; i < m; ++i) {
            pw[i] = static_cast<double>(proj.checkpoints[i].enabled ? proj.checkpoints[i].weight : 0);
        }
        size_t pw_dims[2] = {m, 1};
        matvar_t* pw_var = Mat_VarCreate(
            "point_weights", MAT_C_DOUBLE, MAT_T_DOUBLE, 2, pw_dims,
            pw.empty() ? nullptr : pw.data(), 0);
        ok = ok && pw_var && (Mat_VarWrite(mat, pw_var, MAT_COMPRESSION_NONE) == 0);
        if (pw_var) Mat_VarFree(pw_var);

        size_t pp_dims[2] = {m, 5};
        matvar_t* cell = Mat_VarCreate("pathway_points", MAT_C_CELL, MAT_T_CELL, 2, pp_dims, nullptr, 0);
        if (cell) {
            size_t s_dims[2] = {1, 1};
            auto scalar = [&](double value) {
                return Mat_VarCreate(nullptr, MAT_C_DOUBLE, MAT_T_DOUBLE, 2, s_dims, &value, 0);
            };
            for (size_t i = 0; i < m && ok; ++i) {
                const auto& cp = proj.checkpoints[i];
                const QString name = QString::fromStdString(cp.name);
                size_t n_dims[] = {1, static_cast<size_t>(name.size())};
                std::array<matvar_t*, 5> fields{
                    scalar(cp.order > 0 ? static_cast<double>(cp.order) : static_cast<double>(i + 1)),
                    scalar(cp.x), scalar(cp.y),
                    Mat_VarCreate(nullptr, MAT_C_CHAR, MAT_T_UTF16, 2, n_dims,
                                  const_cast<QChar*>(name.constData()), 0),
                    scalar(cp.enabled ? 1.0 : 0.0)};
                for (size_t col = 0; col < fields.size(); ++col) {
                    ok = ok && fields[col] != nullptr;
                    Mat_VarSetCell(cell, static_cast<int>(i + col * m), fields[col]);
                }
            }
            ok = ok && (Mat_VarWrite(mat, cell, MAT_COMPRESSION_NONE) == 0);
            Mat_VarFree(cell);
        } else {
            ok = false;
        }
    }

    if (Mat_Close(mat) != 0 || !ok) {
        out_error = "写入 .mat 变量失败";
        return false;
    }
    QFile saved(staged.fileName());
    QSaveFile target(QString::fromStdString(path));
    if (!saved.open(QIODevice::ReadOnly) || !target.open(QIODevice::WriteOnly)) {
        out_error = "无法保存 MAT 文件: " + path;
        return false;
    }
    char buffer[65536];
    for (qint64 count; (count = saved.read(buffer, sizeof(buffer))) != 0;) {
        if (count < 0 || target.write(buffer, count) != count) {
            out_error = "写入 MAT 文件失败: " + path;
            return false;
        }
    }
    if (target.commit()) return true;
    out_error = target.errorString().toStdString();
    return false;
#endif
}

ImportResult finalize_imported_project(CamProject proj, int line_num) {
    ImportResult res;
    res.line_num = std::max(1, line_num);
    res.warnings = validate_project(proj);
    res.diagnostics = lint_project(proj);
    for (const auto& d : res.diagnostics) {
        if (d.severity == 1) {
            res.ok = false;
            res.proj = std::move(proj);
            res.error_message = d.message;
            return res;
        }
    }

    if (proj.control_points.size() >= 2) {
        ForwardResult fwd = evaluate_project_forward(proj);
        if (!fwd.front_route.empty()) {
            res.body_offset_warning = check_initial_body_offset_consistency(proj, fwd);
            res.forward = std::move(fwd);
        } else if (!fwd.geometry_error.empty()) {
            res.warnings.push_back(fwd.geometry_error);
        }
    }

    res.ok = true;
    res.proj = std::move(proj);
    return res;
}

ImportResult import_project_from_cam_or_mat(const std::string& path) {
    ImportResult out;
    const std::filesystem::path fs_path = path_from_utf8(path);
    std::string ext = path_to_utf8(fs_path.extension());
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });

    if (ext == ".mat") {
        int line_num = 1;
        std::string err;
        auto mat_proj = load_mat_project(path, line_num, err);
        if (!mat_proj.has_value()) {
            out.ok = false;
            out.error_message = err;
            return out;
        }
        return finalize_imported_project(std::move(*mat_proj), line_num);
    }

    std::string text;
    std::string err;
    if (!read_utf8_file(path, text, err)) {
        out.ok = false;
        out.error_message = err;
        return out;
    }

    try {
        const bool encrypted = is_cam_package(text);
        CamProject proj = parse_cam_text(encrypted ? decode_cam_package(text) : text);
        proj.encrypted_cam_package = encrypted;
        return finalize_imported_project(std::move(proj), 1);
    } catch (const std::exception& ex) {
        out.ok = false;
        out.error_message = ex.what();
        return out;
    }
}

bool encode_cam_file(const CamProject& proj, std::string& bytes, std::string& error) {
    try {
        auto text = serialize_cam_text(proj);
        bytes = proj.encrypted_cam_package ? encode_cam_package(text) : std::move(text);
        return true;
    } catch (const std::exception& e) {
        bytes.clear();
        error = e.what();
        return false;
    }
}

std::string ai_main_cam_path(const std::string& project_path) {
    if (project_path.empty()) return {};
    std::error_code ec;
    auto path = std::filesystem::absolute(path_from_utf8(project_path), ec);
    if (ec) return {};
    auto ext = path_to_utf8(path.extension());
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char ch) { return std::tolower(ch); });
    if (ext != ".cam") path.replace_extension(".cam");
    return path_to_utf8(path);
}

bool save_project_cam(
    const CamProject& proj,
    const std::string& path,
    std::vector<ProjectDiagnostic>& out_diagnostics,
    std::string& out_saved_path,
    std::string& out_error) {
    std::filesystem::path fs_path = path_from_utf8(path);
    std::string ext = path_to_utf8(fs_path.extension());
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    if (ext != ".cam") {
        fs_path += ".cam";
    }
    out_saved_path = path_to_utf8(fs_path);

    out_diagnostics = lint_project(proj);
    for (const auto& d : out_diagnostics) {
        if (d.severity == 1) {
            out_error = d.message;
            return false;
        }
    }

    return write_cam_file(proj, out_saved_path, out_error);
}

std::string autosave_ai_checkpoint(
    const CamProject& proj,
    int round_idx,
    const std::string& base_dir,
    const std::string& stem,
    std::string* out_error) {
    std::filesystem::path out_dir = path_from_utf8(base_dir) / "data_temp";
    std::error_code ec;
    std::filesystem::create_directories(out_dir, ec);
    if (ec) {
        if (out_error) *out_error = "无法创建检查点目录: " + path_to_utf8(out_dir) + " (" + ec.message() + ")";
        return {};
    }
    const auto clean_stem = stem.empty() ? "untitled" : path_to_utf8(path_from_utf8(stem).filename());
    auto target = out_dir / path_from_utf8(clean_stem + "_" + std::to_string(round_idx) + ".cam");
    std::string err;
    const std::string target_utf8 = path_to_utf8(target);
    if (!write_cam_file(proj, target_utf8, err)) {
        if (out_error) *out_error = err;
        return {};
    }
    return target_utf8;
}

} // namespace cam
