// ConfigFiles: the parameter files that rover_configs installs, read for the command line tools.
#pragma once

#include <set>
#include <string>
#include <vector>

#include "rclcpp/parameter.hpp"

namespace rover_can_bus
{

/// Finds and reads the ROS parameter files below one folder: `can/names.yaml`,
/// `can/supervisor.yaml`, `ros/can_supervisor.yaml` and the others of share/rover_configs.
/**
 * \code{.cpp}
 * const rover_can_bus::ConfigFiles files = rover_can_bus::ConfigFiles::installed();
 * const std::string node = files.node_of("can/supervisor.yaml");
 * const auto names = files.parameters("can/names.yaml", node);
 * EXPECT_FALSE(names.empty());
 * \endcode
 */
class ConfigFiles
{
public:
  /// `folder` holds the files by the same relative paths as configs/ does.
  explicit ConfigFiles(std::string folder);

  /// The share folder of the package rover_configs.
  /// \throws ament_index_cpp::PackageNotFoundError when it is not installed.
  static ConfigFiles installed();

  /// The full path of `relative`. \throws std::runtime_error naming it when there is no file.
  std::string path(const std::string & relative) const;

  /// The one node block of a settings file, without a leading `/`.
  /// \throws std::runtime_error when the file holds the block of no node or of several.
  std::string node_of(const std::string & relative) const;

  /// The parameters of the file that apply to `node`: its own block and a `/**` block. With
  /// `only` not empty, just those names. \throws std::runtime_error when the file cannot be read.
  std::vector<rclcpp::Parameter> parameters(
    const std::string & relative, const std::string & node,
    const std::set<std::string> & only = {}) const;

private:
  std::string folder_;
};

}  // namespace rover_can_bus
