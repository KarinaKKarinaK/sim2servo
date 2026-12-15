#pragma once

#include <filesystem>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace sim2servo_ros {

// Absolute paths are used as given; relative ones resolve against this package's share
// directory, where the robot YAMLs (robots/) and the beam policy (examples/beam/) are installed.
inline std::filesystem::path resolve_path(const std::string& path) {
  const std::filesystem::path p(path);
  if (p.empty() || p.is_absolute()) return p;
  return std::filesystem::path(ament_index_cpp::get_package_share_directory("sim2servo_ros")) / p;
}

}  // namespace sim2servo_ros
