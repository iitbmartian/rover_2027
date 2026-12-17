// What a wheel board is sent to turn its motors: the duty of its two joints into one motors frame.
// No ROS.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_actuators
{

struct WheelDuty
{
  double drive = 0.0;  // -1 to 1, positive forward
  double steer = 0.0;  // -1 to 1, positive left
};

// Example, for the board fr:
//   MotorFrameCodec codec(motors_message);
//   WheelDuty duty;
//   uint8_t sequence = 0;
//   if (codec.read(names, effort, "fr", duty).empty()) { send(codec.frame(duty, sequence)); }
class MotorFrameCodec
{
public:
  MotorFrameCodec() = default;
  // motors: the fields drive, steer, sequence, in that order.
  explicit MotorFrameCodec(rover_can_bus::codec::Message motors);

  // The duty of joints <wheel>_drive and <wheel>_steer. Empty: both are there and within -1 to 1.
  // Else why the command is refused, and duty is left alone.
  std::string read(
    const std::vector<std::string> & names, const std::vector<double> & effort,
    const std::string & wheel, WheelDuty & duty) const;

  // The data of the next motors frame. Each call takes the next sequence number, 1 to 255;
  // 0 is the driver's safe frame. nullopt when a value does not fit the layout.
  std::optional<rover_can_bus::codec::Data> frame(const WheelDuty & duty, uint8_t & sequence) const;

  const rover_can_bus::codec::Message & message() const {return motors_;}

private:
  rover_can_bus::codec::Message motors_;
};

}  // namespace rover_actuators
