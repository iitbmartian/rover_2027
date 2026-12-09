// Shoulder and elbow ODrives, the sending side: start sequence, readiness as rover_sensors reports
// it, joint commands to motor frames. No ROS. Times are seconds of a clock that never jumps.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "rover_actuators/shared/motor_command.hpp"
#include "rover_can/codec/odrive.hpp"

namespace rover_actuators
{

using rover_can::codec::AxisStatus;
using rover_can::codec::kAxes;

// Ids, gear ratios, zero offsets, frame layouts, states and the heartbeat timeout have no value
// here: configs/ gives them (configs/can/nodes.yaml, classes/odrive.yaml, boards/<axis>.yaml).
struct OdriveConfig
{
  std::array<bool, kAxes> active{true, true};
  std::array<uint8_t, kAxes> node_ids{};
  std::array<double, kAxes> gear_ratios{};  // motor turns per joint turn
  std::array<double, kAxes> zero_offsets_turns{};  // motor turns at joint 0
  std::array<double, kAxes> directions{1.0, 1.0};  // +1 or -1

  // Limits at the joint, 0: none. A command outside a limit is refused whole.
  std::array<double, kAxes> max_velocity{0.0, 0.0};  // rad/s, at most this speed either way
  // rad, a position is refused when outside min_position..max_position; no limit unless
  // max_position is above min_position
  std::array<double, kAxes> min_position{0.0, 0.0};
  std::array<double, kAxes> max_position{0.0, 0.0};

  // type and length of each frame; node_id is filled per axis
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

  double heartbeat_timeout = 0.0;  // s, an older status does not make an axis ready
  // s, the control mode is sent again this long after it was last sent, while commands flow: a
  // dropped frame heals, repeating the same mode is harmless. 0 sends it only on a change.
  double mode_resend_period = 1.0;
};

enum class Change {kNone, kBecameReady, kLostReady};

struct ArmTarget
{
  bool position_control = true;
  std::array<double, kAxes> position{};  // rad at the joint
  std::array<double, kAxes> velocity{};  // rad/s at the joint
};

enum class Refusal {kNone, kNotReady, kBadValue, kOutOfLimit};

// Example: one arm command, after the statuses of rover_sensors came in:
//   OdriveArm arm(config);
//   arm.status(0, shoulder_status, ready, now);
//   std::vector<OutFrame> frames;
//   const ArmTarget target{true, {0.3, -0.2}, {}};
//   if (arm.command(target, now, frames) == Refusal::kNone) {send(frames);}
class OdriveArm
{
public:
  explicit OdriveArm(const OdriveConfig & config)
  : config_(config) {}

  // The start sequence for every active axis whose status has not confirmed it yet: closed loop,
  // then position control. Call at the retry period. Empty while every axis is confirmed. An axis
  // that loses readiness is started again.
  std::vector<OutFrame> start_frames();

  // A status of axis, received now. ready: what the reading side said. age: s since its stamp, an
  // old status (one that waited in a queue) counts from then. Inactive axes are ignored.
  Change status(
    std::size_t axis, const AxisStatus & status, bool ready, double now, double age = 0.0);

  // kLostReady once when the newest status of a ready axis has become too old.
  Change check(std::size_t axis, double now);

  bool ready(std::size_t axis, double now) const;
  bool all_active_ready(double now) const;
  const AxisStatus & status(std::size_t axis) const {return axes_[axis].status;}

  // The frames of one command, a change of control mode ahead of its setpoint. Nothing is sent for
  // any axis unless all active axes are ready and all their values can be encoded.
  Refusal command(const ArmTarget & target, double now, std::vector<OutFrame> & out);

  double motor_turns(std::size_t axis, double rad) const;
  double motor_turns_per_s(std::size_t axis, double rad_per_s) const;

private:
  struct Axis
  {
    AxisStatus status;
    std::optional<double> heard;  // time the last status arrived
    bool said_ready = false;  // what it said
    std::optional<uint32_t> mode;  // control mode the ODrive was last told, none: not known
    double mode_sent = 0.0;  // time it was told
    bool start_sent = false;
    bool started = false;  // a status confirmed the start sequence
    bool was_ready = false;
  };

  bool outside_limits(std::size_t axis, const ArmTarget & target) const;
  OutFrame frame(const FrameSpec & spec, std::size_t axis) const;
  void lose(Axis & a);
  bool mode_due(std::size_t axis, uint32_t mode, double now) const;
  std::optional<OutFrame> mode_frame(std::size_t axis, uint32_t mode) const;

  OdriveConfig config_;
  std::array<Axis, kAxes> axes_;
};

}  // namespace rover_actuators
