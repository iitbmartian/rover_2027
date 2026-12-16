// One ODrive axis (the shoulder or the elbow), the sending side: start sequence, readiness as
// rover_sensors reports it, joint commands to motor frames. No ROS. Times are seconds of a clock
// that never jumps. Each axis has its own node and is judged alone: the other axis has no say.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "rover_actuators/shared/motor_command.hpp"
#include "rover_can_bus/codec/odrive.hpp"

namespace rover_actuators
{

using rover_can_bus::codec::AxisStatus;

// The id, gear ratio, zero offset, frame layouts, states and the heartbeat timeout have no value
// here: configs/ gives them (configs/can/nodes.yaml, classes/odrive.yaml, boards/<board>.yaml).
struct OdriveConfig
{
  uint8_t node_id = 0;
  double gear_ratio = 0.0;  // motor turns per joint turn
  double zero_offset_turns = 0.0;  // motor turns at joint 0
  double direction = 1.0;  // +1 or -1

  // Limits at the joint, 0: none. A command outside a limit is refused.
  double max_velocity = 0.0;  // rad/s, at most this speed either way
  // rad, a position is refused when outside min_position..max_position; no limit unless
  // max_position is above min_position
  double min_position = 0.0;
  double max_position = 0.0;

  // type and length of each frame; node_id is filled from node_id
  FrameSpec axis_state;
  FrameSpec controller_mode;
  FrameSpec input_pos;
  FrameSpec input_vel;

  // bytes without a field, such as the torque feed forward, are sent as zero
  codec::Field requested_state;
  codec::Field control_mode, input_mode;
  codec::Field position, velocity_ff, velocity;

  uint32_t closed_loop_state = 0;
  uint32_t position_mode = 0;
  uint32_t velocity_mode = 0;
  uint32_t passthrough_input = 0;

  double heartbeat_timeout = 0.0;  // s, an older status does not make the axis ready
  // s, the control mode is sent again this long after it was last sent, while commands flow: a
  // dropped frame heals, repeating the same mode is harmless. 0 sends it only on a change.
  double mode_resend_period = 1.0;
};

enum class Change {kNone, kBecameReady, kLostReady};

// What one axis is told: its part of an arm command.
struct AxisTarget
{
  bool position_control = true;
  double position = 0.0;  // rad at the joint
  double velocity = 0.0;  // rad/s at the joint
};

enum class Refusal {kNone, kNotReady, kBadValue, kOutOfLimit};

// Example: the shoulder, after a status of rover_sensors came in:
//   OdriveAxis shoulder(config);
//   shoulder.status(status, ready, now);
//   std::vector<OutFrame> frames;
//   if (shoulder.command(AxisTarget{true, 0.3, 0.0}, now, frames) == Refusal::kNone) {
//     send(frames);
//   }
class OdriveAxis
{
public:
  explicit OdriveAxis(const OdriveConfig & config)
  : config_(config) {}

  // The start sequence while the status has not confirmed it yet: closed loop, then position
  // control. Call at the retry period. Empty once confirmed. An axis that loses readiness is
  // started again.
  std::vector<OutFrame> start_frames();

  // A status received now. ready: what the reading side said. age: s since its stamp, an old status
  // (one that waited in a queue) counts from then.
  Change status(const AxisStatus & status, bool ready, double now, double age = 0.0);

  // kLostReady once when the newest status of a ready axis has become too old.
  Change check(double now);

  bool ready(double now) const;
  const AxisStatus & status() const {return status_;}

  // The frames of one command, a change of control mode ahead of its setpoint. Nothing is sent
  // unless the axis is ready, inside its limits and the values can be encoded.
  Refusal command(const AxisTarget & target, double now, std::vector<OutFrame> & out);

  double motor_turns(double rad) const;
  double motor_turns_per_s(double rad_per_s) const;

private:
  bool outside_limits(const AxisTarget & target) const;
  OutFrame frame(const FrameSpec & spec) const;
  void lose();
  bool mode_due(uint32_t mode, double now) const;
  std::optional<OutFrame> mode_frame(uint32_t mode) const;

  OdriveConfig config_;
  AxisStatus status_;
  std::optional<double> heard_;  // time the last status arrived
  bool said_ready_ = false;  // what it said
  std::optional<uint32_t> mode_;  // control mode the ODrive was last told, none: not known
  double mode_sent_ = 0.0;  // time it was told
  bool start_sent_ = false;
  bool started_ = false;  // a status confirmed the start sequence
  bool was_ready_ = false;
};

}  // namespace rover_actuators
