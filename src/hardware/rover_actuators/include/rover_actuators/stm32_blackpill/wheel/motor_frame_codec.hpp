// What a wheel board is sent to turn its motors: the duty of the eight joints into one motors frame
// per board. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can/codec/codec.hpp"
#include "rover_can/codec/wheels.hpp"

namespace rover_actuators
{

struct WheelDuty
{
  double drive = 0.0;  // -1 to 1, positive forward
  double steer = 0.0;  // -1 to 1, positive left
};

using Duties = std::array<WheelDuty, rover_can::codec::kWheels>;  // fr, fl, br, bl

// Example:
//   MotorFrameCodec codec(motors_message);
//   Duties duties;
//   uint8_t sequence = 0;
//   if (codec.read(names, effort, duties).empty()) { send(codec.frame(duties[0], sequence)); }
class MotorFrameCodec
{
public:
  MotorFrameCodec() = default;
  // motors: the fields drive, steer, sequence, in that order.
  explicit MotorFrameCodec(rover_can::codec::Message motors);

  // The duties of joints <wheel>_drive and <wheel>_steer. Empty: all eight are there and within
  // -1 to 1. Else why the whole command is refused, and duties is left alone.
  std::string read(
    const std::vector<std::string> & names, const std::vector<double> & effort,
    Duties & duties) const;

  // The data of the next motors frame. Each call takes the next sequence number, 1 to 255;
  // 0 is the driver's safe frame. nullopt when a value does not fit the layout.
  std::optional<rover_can::codec::Data> frame(const WheelDuty & duty, uint8_t & sequence) const;

  const rover_can::codec::Message & message() const {return motors_;}

private:
  rover_can::codec::Message motors_;
};

}  // namespace rover_actuators
