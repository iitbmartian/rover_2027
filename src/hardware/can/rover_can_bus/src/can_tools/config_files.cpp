#include "rover_can_bus/can_tools/config_files.hpp"

#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/parameter_map.hpp"

namespace rover_can_bus
{

namespace
{

constexpr char kPackage[] = "rover_configs";

std::string without_slash(const std::string & name)
{
  return !name.empty() && name[0] == '/' ? name.substr(1) : name;
}

bool applies(const std::string & block, const std::string & node)
{
  return without_slash(block) == node || block == "/**" || block == "**";
}

}  // namespace

ConfigFiles::ConfigFiles(std::string folder)
: folder_(std::move(folder))
{
}

ConfigFiles ConfigFiles::installed()
{
  return ConfigFiles(ament_index_cpp::get_package_share_directory(kPackage));
}

std::string ConfigFiles::path(const std::string & relative) const
{
  const std::filesystem::path found = std::filesystem::path(folder_) / relative;
  if (!std::filesystem::is_regular_file(found)) {
    throw std::runtime_error(found.string() + ": no such file");
  }
  return found.string();
}

std::string ConfigFiles::node_of(const std::string & relative) const
{
  const auto blocks = rclcpp::parameter_map_from_yaml_file(path(relative));
  if (blocks.size() != 1) {
    throw std::runtime_error(
      relative + ": expected the block of one node, found " + std::to_string(blocks.size()));
  }
  return without_slash(blocks.begin()->first);
}

std::vector<rclcpp::Parameter> ConfigFiles::parameters(
  const std::string & relative, const std::string & node, const std::set<std::string> & only) const
{
  std::vector<rclcpp::Parameter> found;
  for (const auto & block : rclcpp::parameter_map_from_yaml_file(path(relative))) {
    if (!applies(block.first, node)) {
      continue;
    }
    for (const rclcpp::Parameter & parameter : block.second) {
      if (only.empty() || only.count(parameter.get_name()) > 0) {
        found.push_back(parameter);
      }
    }
  }
  return found;
}

}  // namespace rover_can_bus
