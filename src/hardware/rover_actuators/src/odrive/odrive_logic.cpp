#include "rover_actuators/odrive/odrive_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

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

OutFrame OdriveAxis::frame(const FrameSpec & spec) const
{
  OutFrame out{spec, {}};
  out.spec.node_id = config_.node_id;
  return out;
}

std::optional<OutFrame> OdriveAxis::mode_frame(uint32_t mode) const
{
  OutFrame out = frame(config_.controller_mode);
  if (!codec::encode(out.data, config_.control_mode, mode) ||
    !codec::encode(out.data, config_.input_mode, config_.passthrough_input))
  {
    return std::nullopt;
  }
  return out;
}

// Readiness is gone: the start sequence has to run again and the mode be told again.
void OdriveAxis::lose()
{
  started_ = false;
  start_sent_ = false;
  mode_.reset();
}

bool OdriveAxis::mode_due(uint32_t mode, double now) const
{
  return mode_ != mode ||
         (config_.mode_resend_period > 0.0 && now - mode_sent_ >= config_.mode_resend_period);
}

std::vector<OutFrame> OdriveAxis::start_frames()
{
  if (started_) {
    return {};
  }
  OutFrame state = frame(config_.axis_state);
  const auto mode = mode_frame(config_.position_mode);
  if (!codec::encode(state.data, config_.requested_state, config_.closed_loop_state) || !mode) {
    return {};
  }
  start_sent_ = true;
  mode_.reset();  // the next command says its mode again
  return {state, *mode};
}

bool OdriveAxis::ready(double now) const
{
  return heard_ && now - *heard_ <= config_.heartbeat_timeout && said_ready_;
}

Change OdriveAxis::status(const AxisStatus & status, bool said_ready, double now, double age)
{
  const bool before = ready(now);  // false also after a gap, e.g. a reboot
  status_ = status;
  said_ready_ = said_ready;
  heard_ = now - std::max(age, 0.0);  // a stamp ahead of the clock gains nothing
  const bool after = ready(now);
  if (after) {
    if (!before) {
      mode_.reset();  // the ODrive may have restarted: tell it the mode again
    }
    started_ = started_ || start_sent_;
  }
  const bool was = was_ready_;
  was_ready_ = after;
  if (was == after) {
    return Change::kNone;
  }
  if (!after) {
    lose();
  }
  return after ? Change::kBecameReady : Change::kLostReady;
}

Change OdriveAxis::check(double now)
{
  if (!was_ready_ || ready(now)) {
    return Change::kNone;
  }
  was_ready_ = false;
  lose();
  return Change::kLostReady;
}

double OdriveAxis::motor_turns(double rad) const
{
  return config_.direction * rad * config_.gear_ratio / kTwoPi + config_.zero_offset_turns;
}

double OdriveAxis::motor_turns_per_s(double rad_per_s) const
{
  return config_.direction * rad_per_s * config_.gear_ratio / kTwoPi;
}

bool OdriveAxis::outside_limits(const AxisTarget & target) const
{
  // a value that is not a number is not outside: encoding refuses it
  const double speed = config_.max_velocity;
  if (speed > 0.0 && std::abs(target.velocity) > speed) {
    return true;
  }
  const double low = config_.min_position;
  const double high = config_.max_position;
  return target.position_control && high > low &&
         (target.position < low || target.position > high);
}

Refusal OdriveAxis::command(const AxisTarget & target, double now, std::vector<OutFrame> & out)
{
  out.clear();
  if (!ready(now)) {
    return Refusal::kNotReady;
  }
  if (outside_limits(target)) {
    return Refusal::kOutOfLimit;
  }
  const uint32_t mode = target.position_control ? config_.position_mode : config_.velocity_mode;
  std::vector<OutFrame> frames;
  const bool due = mode_due(mode, now);
  if (due) {
    const auto change = mode_frame(mode);
    if (!change) {
      return Refusal::kBadValue;
    }
    frames.push_back(*change);
  }
  const double speed = motor_turns_per_s(target.velocity);
  if (target.position_control) {
    OutFrame setpoint = frame(config_.input_pos);
    if (!codec::encode(setpoint.data, config_.position, motor_turns(target.position)) ||
      !encode_saturated(setpoint.data, config_.velocity_ff, speed))
    {
      return Refusal::kBadValue;
    }
    frames.push_back(setpoint);
  } else {
    OutFrame setpoint = frame(config_.input_vel);
    if (!codec::encode(setpoint.data, config_.velocity, speed)) {
      return Refusal::kBadValue;
    }
    frames.push_back(setpoint);
  }
  if (due) {
    mode_sent_ = now;
  }
  mode_ = mode;
  out = std::move(frames);
  return Refusal::kNone;
}

}  // namespace rover_actuators
