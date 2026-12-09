// The four wheel boards: their order and their names in topics. No ROS.
#pragma once

#include <array>
#include <cctype>
#include <cstddef>
#include <string>
#include <utility>

namespace rover_can::codec
{

constexpr std::size_t kWheels = 4;
// the order of the wheels in hw/drive/duty (the joint names of rover_drive_joints)
constexpr std::array<const char *, kWheels> kWheelNames{"fr", "fl", "br", "bl"};

// "{w}" and "{device}" are the wheel in lower case, "{W}" in upper case.
inline std::string for_wheel(std::string topic, const std::string & wheel)
{
  std::string upper = wheel;
  for (char & c : upper) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  for (const auto & [key, text] :
    {std::pair<std::string, std::string>{"{w}", wheel}, {"{W}", upper}, {"{device}", wheel}})
  {
    const auto at = topic.find(key);
    if (at != std::string::npos) {
      topic.replace(at, key.size(), text);
    }
  }
  return topic;
}

}  // namespace rover_can::codec
