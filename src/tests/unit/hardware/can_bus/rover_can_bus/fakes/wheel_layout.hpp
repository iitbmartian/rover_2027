// The wheel board class of configs/can/classes/wheel.yaml as a BoardLayout, for the unit tests.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"

namespace fakes
{

/// The frames of the wheel class the board collector reads: sensors, motors, heartbeat_reply.
inline rover_can_bus::supervisor::BoardLayout wheel_layout()
{
  using rover_can_bus::codec::Type;
  using rover_can_bus::supervisor::BoardLayout;
  using rover_can_bus::supervisor::FieldLayout;
  using rover_can_bus::supervisor::FrameLayout;
  const std::optional<int64_t> unknown = -32768;
  BoardLayout layout;
  layout.name = "wheel";
  layout.heartbeat = "heartbeat_reply";
  layout.restarted_bit = 0;
  FrameLayout sensors{"sensors", "rx", 4, 8, 0.02, {}};
  sensors.fields = {
    FieldLayout{"drive_current", 0, Type::kInt16, 0.01, "A", unknown, {}},
    FieldLayout{"steer_current", 2, Type::kInt16, 0.01, "A", unknown, {}},
    FieldLayout{"drive_velocity", 4, Type::kInt16, 0.001, "rad/s", unknown, {}},
    FieldLayout{"steer_angle", 6, Type::kInt16, 0.0001, "rad", unknown, {}}};
  FrameLayout motors{"motors", "tx", 9, 5, 0.01, {}};
  motors.fields = {
    FieldLayout{"drive", 0, Type::kInt16, 0.001, "duty", {}, {}},
    FieldLayout{"steer", 2, Type::kInt16, 0.001, "duty", {}, {}},
    FieldLayout{"sequence", 4, Type::kUint8, 1.0, "count", {}, {}}};
  FrameLayout reply{"heartbeat_reply", "rx", 6, 8, 0.0, {}};
  reply.fields = {
    FieldLayout{"sum", 0, Type::kUint16, 1.0, "count", {}, {}},
    FieldLayout{"state", 2, Type::kUint8, 1.0, "bits", {}, {}},
    FieldLayout{"protocol_version", 3, Type::kUint8, 1.0, "count", {}, {}},
    FieldLayout{"config_hash", 4, Type::kUint16, 1.0, "count", {}, {}},
    FieldLayout{"last_sequence", 6, Type::kUint8, 1.0, "count", {}, {}},
    FieldLayout{"overflows", 7, Type::kUint8, 1.0, "count", {}, {}}};
  layout.frames = {sensors, motors, reply};
  return layout;
}

}  // namespace fakes
