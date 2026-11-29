#pragma once

#include "core/types.h"
#include <optional>
#include <string>
#include <vector>

namespace cam {

struct ImportResult {
    bool ok = false;
    std::string error_message;
    CamProject proj;
    std::optional<ForwardResult> forward;
    std::vector<std::string> warnings;
    std::vector<ProjectDiagnostic> diagnostics;
    std::string body_offset_warning;
    int line_num = 1;
};

CamProject parse_cam_text(const std::string& text);

std::string serialize_cam_text(
    const CamProject& proj,
    std::optional<int64_t> now_utc = std::nullopt);

bool encode_cam_file(const CamProject& proj, std::string& bytes, std::string& error);
std::string ai_main_cam_path(const std::string& project_path);

std::string check_initial_body_offset_consistency(
    const CamProject& proj,
    const ForwardResult& fwd);

std::optional<CamProject> load_mat_project(
    const std::string& path,
    int& out_line_num,
    std::string& out_error);

bool save_mat_project(
    const std::string& path,
    const CamProject& proj,
    int line_num,
    std::string& out_error);

ImportResult import_project_from_cam_or_mat(const std::string& path);

ImportResult finalize_imported_project(
    CamProject proj,
    int line_num = 1);

bool save_project_cam(
    const CamProject& proj,
    const std::string& path,
    std::vector<ProjectDiagnostic>& out_diagnostics,
    std::string& out_saved_path,
    std::string& out_error);

std::string autosave_ai_checkpoint(
    const CamProject& proj,
    int round_idx,
    const std::string& base_dir,
    const std::string& stem,
    std::string* out_error = nullptr);

} // namespace cam
