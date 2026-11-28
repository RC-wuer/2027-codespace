#pragma once
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace wuer_config {
inline std::string config_path(const std::string &name) {
  const char *directory = std::getenv("ROBOCON_WUER_CONFIG_DIR");
  return (directory && *directory ? std::string(directory) :
    ament_index_cpp::get_package_share_directory("wuer_config") + "/config") + "/" + name;
}
inline std::string runtime_path(const std::string &name) {
  const char *directory = std::getenv("ROBOCON_RUNTIME_DIR");
  if (!directory || !*directory) {
    throw std::runtime_error("Source tools/env.bash before running Wuer nodes");
  }
  return std::string(directory) + "/wuer/" + name;
}
}
