// Shoulder and elbow ODrives: start sequence, readiness from the heartbeat, joint commands to motor
// frames. No ROS. Times are seconds of a clock that never jumps.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "rover_actuation/arm_logic.hpp"

namespace rover_actuation
{

constexpr std::size_t kAxes = 2;  // shoulder, elbow

struct OdriveConfig
{
  std::array<bool, kAxes> active{true, true};
  std::array<uint8_t, kAxes> node_ids{6, 7};
  std::array<double, kAxes> gear_ratios{100.0, 50.0};  // motor turns per joint turn
  std::array<double, kAxes> zero_offsets_turns{0.0, 0.0};  // motor turns at joint 0
  std::array<double, kAxes> directions{1.0, 1.0};  // +1 or -1

  // type and length of each frame; node_id is filled per axis
  FrameSpec axis_state{0, 7, 4};
  FrameSpec controller_mode{0, 11, 8};
  FrameSpec input_pos{0, 12, 8};
  FrameSpec input_vel{0, 13, 8};
  uint8_t heartbeat_type = 1;

  // bytes without a field, such as the torque feed forward, are sent as zero
  Field heartbeat_error, heartbeat_state, heartbeat_result;
  Field requested_state;
  Field control_mode, input_mode;
  Field position, velocity_ff, velocity;

  uint32_t closed_loop_state = 8;
  uint32_t success_result = 0;
  uint32_t position_mode = 3;
  uint32_t velocity_mode = 2;
  uint32_t passthrough_input = 1;

  double heartbeat_timeout = 0.5;  // s, an older heartbeat does not make an axis ready
  // s, the control mode is sent again this long after it was last sent, while commands flow: a
  // dropped frame heals, repeating the same mode is harmless. 0 sends it only on a change.
  double mode_resend_period = 1.0;
};

struct AxisStatus
{
  uint32_t error = 0;
  uint32_t state = 0;
  uint32_t result = 0;
};

enum class Change {kNone, kBecameReady, kLostReady};

struct ArmTarget
{
  bool position_control = true;
  std::array<double, kAxes> position{};  // rad at the joint
  std::array<double, kAxes> velocity{};  // rad/s at the joint
};

enum class Refusal {kNone, kNotReady, kBadValue};

class OdriveArm
{
public:
  explicit OdriveArm(const OdriveConfig & config)
  : config_(config) {}

  // The start sequence for every active axis whose heartbeat has not confirmed it yet: closed loop,
  // then position control. Call at the retry period. Empty while every axis is confirmed. An axis
  // that loses readiness is started again.
  std::vector<OutFrame> start_frames();

  // A heartbeat of axis. Short frames and inactive axes are ignored.
  // *decoded (if given) tells whether the frame could be read
  Change heartbeat(
    std::size_t axis, const Data & data, int length, double now, bool * decoded = nullptr);

  // kLostReady once when the heartbeat of a ready axis has become too old.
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
    std::optional<double> heard;  // time of the last heartbeat
    std::optional<uint32_t> mode;  // control mode the ODrive was last told, none: not known
    double mode_sent = 0.0;  // time it was told
    bool start_sent = false;
    bool started = false;  // the heartbeat confirmed the start sequence
    bool was_ready = false;
  };

  OutFrame frame(const FrameSpec & spec, std::size_t axis) const;
  void lose(Axis & a);
  bool mode_due(std::size_t axis, uint32_t mode, double now) const;
  std::optional<OutFrame> mode_frame(std::size_t axis, uint32_t mode) const;

  OdriveConfig config_;
  std::array<Axis, kAxes> axes_;
};

}  // namespace rover_actuation
