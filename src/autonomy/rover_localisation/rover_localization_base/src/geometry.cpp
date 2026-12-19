#include "rover_localization_base/geometry.hpp"

#include <stdexcept>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "yaml-cpp/yaml.h"

namespace rover_localization_base
{

std::string default_geometry_path()
{
  return ament_index_cpp::get_package_share_directory("rover_description") +
         "/config/rover_kinematics.yaml";
}

Wheels load_wheels(const std::string & path)
{
  try {
    const YAML::Node rover = YAML::LoadFile(path)["rover"];
    Wheels out;
    out.radius = rover["geometry"]["wheel_radius"].as<double>();
    for (size_t i = 0; i < kWheels.size(); ++i) {
      const YAML::Node w = rover["wheels"][kStations[i]];
      std::string lower = kStations[i];
      for (char & c : lower) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      }
      out.stations[i] = {w["x"].as<double>(), w["y"].as<double>(), lower + "_drive",
        lower + "_steer"};
    }
    return out;
  } catch (const std::exception & why) {
    throw std::runtime_error("parameter kinematics_file: cannot use " + path + ": " + why.what());
  }
}

}  // namespace rover_localization_base
