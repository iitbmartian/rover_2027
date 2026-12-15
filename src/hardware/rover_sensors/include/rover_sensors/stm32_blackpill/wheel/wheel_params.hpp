// The values of the wheel class that the wheel boards' frames are read with: the layouts of the
// sensors, heartbeat reply and limit frames, the state bits and the protocol version. All of them
// come from configs/can/boards.yaml (class wheel), through the parameters of the node.
#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/wheel/board_state.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_frame_codec.hpp"

namespace rover_sensors
{

// Example: in WheelDecoder:
//   const WheelParams params = WheelParams::read(node);
//   params.sensors.type();      // the type of the sensors frame
struct WheelParams
{
  WheelFrameCodec sensors, reply, limit;
  StateBits bits;
  int protocol_version;

  // Declares and reads them. std::invalid_argument naming the parameter for a value that is
  // unset or wrong, and when the three frames share one type.
  static WheelParams read(rclcpp::Node & node)
  {
    const RequiredParams required(node, "wheel");
    WheelParams params{
      layout(
        required, "sensors", {"drive_current", "steer_current", "drive_velocity", "steer_angle"}),
      layout(
        required, "heartbeat_reply",
        {"sum", "state", "protocol_version", "config_hash", "last_sequence", "overflows"}),
      layout(required, "limit", {"left", "right"}),
      state_bits(required),
      static_cast<int>(required.integer("protocol_version", 0, 255))};
    if (params.sensors.type() == params.reply.type() ||
      params.sensors.type() == params.limit.type() || params.reply.type() == params.limit.type())
    {
      throw std::invalid_argument(
              "parameters sensors.type, heartbeat_reply.type and limit.type must differ");
    }
    return params;
  }

private:
  // The frame and its fields, with each field's .invalid where the file gives one.
  static WheelFrameCodec layout(
    const RequiredParams & required, const std::string & name,
    const std::vector<std::string> & fields)
  {
    const codec::Message message = required.message(name, fields);
    std::vector<std::optional<int64_t>> invalid;
    for (const auto & field : fields) {
      invalid.push_back(required.optional_integer(name + "." + field + ".invalid"));
    }
    return WheelFrameCodec(message, invalid);
  }

  static StateBits state_bits(const RequiredParams & required)
  {
    const auto bit = [&required](const std::string & name) {
        return static_cast<int>(required.integer("state_bits." + name, 0, 7));
      };
    StateBits bits;
    bits.restarted = bit("restarted");
    bits.limit_left = bit("limit_left");
    bits.limit_right = bit("limit_right");
    bits.steer_cut = bit("steer_cut");
    bits.filter_fault = bit("filter_fault");
    bit("motors_timed_out");  // read by nobody here: declared so that every key of the file is
    return bits;
  }
};

}  // namespace rover_sensors
