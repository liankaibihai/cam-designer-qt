#pragma once

#include <string>
#include <string_view>

namespace cam {

bool is_cam_package(std::string_view data);
std::string decode_cam_package(std::string_view data);
std::string encode_cam_package(std::string_view text);

} // namespace cam
