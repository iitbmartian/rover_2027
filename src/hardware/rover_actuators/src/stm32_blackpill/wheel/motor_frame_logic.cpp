#include "rover_actuators/stm32_blackpill/wheel/motor_frame_codec.hpp"

#include <cmath>
#include <utility>

namespace rover_actuators
{

MotorFrameCodec::MotorFrameCodec(rover_can_bus::codec::Message motors)
: motors_(std::move(motors)) {}

std::string MotorFrameCodec::read(
  const std::vector<std::string> & names, const std::vector<double> & effort,
  const std::string & wheel, WheelDuty & duty) const
{
  if (names.size() != effort.size()) {
    return "names and efforts differ in number";
  }
  WheelDuty found;
  for (const bool drive : {true, false}) {
    const std::string joint = wheel + (drive ? "_drive" : "_steer");
    std::size_t at = 0;
    while (at < names.size() && names[at] != joint) {
      ++at;
    }
    if (at == names.size()) {
      return "no duty for " + joint;
    }
    if (!(std::abs(effort[at]) <= 1.0)) {  // also not a number
      return joint + " duty " + std::to_string(effort[at]) + " is outside -1..1";
    }
    (drive ? found.drive : found.steer) = effort[at];
  }
  duty = found;
  return "";
}

std::optional<rover_can_bus::codec::Data> MotorFrameCodec::frame(
  const WheelDuty & duty, uint8_t & sequence) const
{
  sequence = sequence == 255 ? 1 : static_cast<uint8_t>(sequence + 1);
  return rover_can_bus::codec::write(
    motors_, {duty.drive, duty.steer, static_cast<double>(sequence)});
}

}  // namespace rover_actuators
