#pragma once

#include "core/project_io.h"
#include "core/types.h"
#include <optional>
#include <string>
#include <vector>

namespace cam::gui {

std::optional<CamProject> parse_camx_json(
    const std::string& json_text,
    std::string& out_error);

std::string serialize_camx_json(const CamProject& proj);

ImportResult import_project_unified(const std::string& path);

bool save_project_unified(
    const CamProject& proj,
    const std::string& path,
    std::vector<ProjectDiagnostic>& out_diagnostics,
    std::string& out_saved_path,
    std::string& out_error,
    int line_num = 1);

} // namespace cam::gui
