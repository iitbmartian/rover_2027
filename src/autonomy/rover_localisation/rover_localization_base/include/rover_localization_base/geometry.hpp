// The wheel stations of the rover, from the geometry file of rover_description.
#pragma once

#include <array>
#include <string>

namespace rover_localization_base
{

constexpr std::array<const char *, 4> kWheels = {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"};
// the station names of the geometry file, in the order of kWheels
constexpr std::array<const char *, 4> kStations = {"FL", "FR", "BL", "BR"};

struct Station
{
  double x = 0.0;  // m, forward of the rover centre
  double y = 0.0;  // m, left of the rover centre
  std::string drive_joint;  // as the drive stack's feedback names it, <w>_drive
  std::string steer_joint;
};

struct Wheels
{
  double radius = 0.0;  // m
  std::array<Station, 4> stations;  // in the order of kWheels
};

// rover_description's config/rover_kinematics.yaml
std::string default_geometry_path();

// Throws std::runtime_error naming the file when it cannot be used. Every adapter has already
// turned its own joint names and signs into <w>_drive and <w>_steer, positive forward and to the
// left.
Wheels load_wheels(const std::string & path);

}  // namespace rover_localization_base
