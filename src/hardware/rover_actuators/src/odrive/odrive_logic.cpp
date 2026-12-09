#include "rover_actuators/odrive/odrive_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rover_actuators
{
namespace
{

constexpr double kTwoPi = 6.283185307179586476925286766559;

template<typename T>
double clamp_to(double raw)
{
  return std::clamp<double>(raw, std::numeric_limits<T>::min(), std::numeric_limits<T>::max());
}

// The velocity feed forward only helps the position loop: too large a value is limited to what the
// field holds, as the largest value in that direction. False when it is not finite.
bool encode_saturated(codec::Data & data, codec::Field field, double value)
{
  if (!std::isfinite(value)) {
    return false;
  }
  double raw = std::nearbyint(value / field.scale);
  switch (field.type) {
    case codec::Type::kUint8: raw = clamp_to<uint8_t>(raw); break;
    case codec::Type::kInt8: raw = clamp_to<int8_t>(raw); break;
    case codec::Type::kUint16: raw = clamp_to<uint16_t>(raw); break;
    case codec::Type::kInt16: raw = clamp_to<int16_t>(raw); break;
    case codec::Type::kUint32: raw = clamp_to<uint32_t>(raw); break;
    case codec::Type::kInt32: raw = clamp_to<int32_t>(raw); break;
    case codec::Type::kFloat32: return codec::encode(data, field, value);
  }
  field.scale = 1.0;
  return codec::encode(data, field, raw);
}

}  // namespace

OutFrame OdriveArm::frame(const FrameSpec & spec, std::size_t axis) const
{
  OutFrame out{spec, {}};
  out.spec.node_id = config_.node_ids[axis];
  return out;
}

std::optional<OutFrame> OdriveArm::mode_frame(std::size_t axis, uint32_t mode) const
{
  OutFrame out = frame(config_.controller_mode, axis);
  if (!codec::encode(out.data, config_.control_mode, mode) ||
    !codec::encode(out.data, config_.input_mode, config_.passthrough_input))
  {
    return std::nullopt;
  }
  return out;
}

// Readiness is gone: the start sequence has to run again and the mode be told again.
void OdriveArm::lose(Axis & a)
{
  a.started = false;
  a.start_sent = false;
  a.mode.reset();
}

bool OdriveArm::mode_due(std::size_t axis, uint32_t mode, double now) const
{
  const Axis & a = axes_[axis];
  return a.mode != mode ||
         (config_.mode_resend_period > 0.0 && now - a.mode_sent >= config_.mode_resend_period);
}

std::vector<OutFrame> OdriveArm::start_frames()
{
  std::vector<OutFrame> states;
  std::vector<OutFrame> modes;
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (!config_.active[i] || axes_[i].started) {
      continue;
    }
    OutFrame state = frame(config_.axis_state, i);
    const auto mode = mode_frame(i, config_.position_mode);
    if (!codec::encode(state.data, config_.requested_state, config_.closed_loop_state) || !mode) {
      continue;
    }
    states.push_back(state);
    modes.push_back(*mode);
    axes_[i].start_sent = true;
    axes_[i].mode.reset();  // the next command says its mode again
  }
  states.insert(states.end(), modes.begin(), modes.end());
  return states;
}

bool OdriveArm::ready(std::size_t axis, double now) const
{
  const Axis & a = axes_[axis];
  return a.heard && now - *a.heard <= config_.heartbeat_timeout && a.said_ready;
}

bool OdriveArm::all_active_ready(double now) const
{
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (config_.active[i] && !ready(i, now)) {
      return false;
    }
  }
  return true;
}

Change OdriveArm::status(
  std::size_t axis, const AxisStatus & status, bool said_ready, double now, double age)
{
  if (axis >= kAxes || !config_.active[axis]) {
    return Change::kNone;
  }
  Axis & a = axes_[axis];
  const bool before = ready(axis, now);  // false also after a gap, e.g. a reboot
  a.status = status;
  a.said_ready = said_ready;
  a.heard = now - std::max(age, 0.0);  // a stamp ahead of the clock gains nothing
  const bool after = ready(axis, now);
  if (after) {
    if (!before) {
      a.mode.reset();  // the ODrive may have restarted: tell it the mode again
    }
    a.started = a.started || a.start_sent;
  }
  const bool was = a.was_ready;
  a.was_ready = after;
  if (was == after) {
    return Change::kNone;
  }
  if (!after) {
    lose(a);
  }
  return after ? Change::kBecameReady : Change::kLostReady;
}

Change OdriveArm::check(std::size_t axis, double now)
{
  Axis & a = axes_[axis];
  if (!a.was_ready || ready(axis, now)) {
    return Change::kNone;
  }
  a.was_ready = false;
  lose(a);
  return Change::kLostReady;
}

double OdriveArm::motor_turns(std::size_t axis, double rad) const
{
  return config_.directions[axis] * rad * config_.gear_ratios[axis] / kTwoPi +
         config_.zero_offsets_turns[axis];
}

double OdriveArm::motor_turns_per_s(std::size_t axis, double rad_per_s) const
{
  return config_.directions[axis] * rad_per_s * config_.gear_ratios[axis] / kTwoPi;
}

bool OdriveArm::outside_limits(std::size_t axis, const ArmTarget & target) const
{
  // a value that is not a number is not outside: encoding refuses it
  const double speed = config_.max_velocity[axis];
  if (speed > 0.0 && std::abs(target.velocity[axis]) > speed) {
    return true;
  }
  const double low = config_.min_position[axis];
  const double high = config_.max_position[axis];
  return target.position_control && high > low &&
         (target.position[axis] < low || target.position[axis] > high);
}

Refusal OdriveArm::command(const ArmTarget & target, double now, std::vector<OutFrame> & out)
{
  out.clear();
  if (!all_active_ready(now)) {
    return Refusal::kNotReady;
  }
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (config_.active[i] && outside_limits(i, target)) {
      return Refusal::kOutOfLimit;
    }
  }
  const uint32_t mode = target.position_control ? config_.position_mode : config_.velocity_mode;
  std::vector<OutFrame> frames;
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (!config_.active[i]) {
      continue;
    }
    if (mode_due(i, mode, now)) {
      const auto change = mode_frame(i, mode);
      if (!change) {
        return Refusal::kBadValue;
      }
      frames.push_back(*change);
    }
    const double speed = motor_turns_per_s(i, target.velocity[i]);
    if (target.position_control) {
      OutFrame setpoint = frame(config_.input_pos, i);
      if (!codec::encode(setpoint.data, config_.position, motor_turns(i, target.position[i])) ||
        !encode_saturated(setpoint.data, config_.velocity_ff, speed))
      {
        return Refusal::kBadValue;
      }
      frames.push_back(setpoint);
    } else {
      OutFrame setpoint = frame(config_.input_vel, i);
      if (!codec::encode(setpoint.data, config_.velocity, speed)) {
        return Refusal::kBadValue;
      }
      frames.push_back(setpoint);
    }
  }
  for (std::size_t i = 0; i < kAxes; ++i) {
    if (config_.active[i]) {
      if (mode_due(i, mode, now)) {
        axes_[i].mode_sent = now;
      }
      axes_[i].mode = mode;
    }
  }
  out = std::move(frames);
  return Refusal::kNone;
}

}  // namespace rover_actuators
