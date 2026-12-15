// An ODrive, the reading side: the heartbeat decoded and whether its axis is ready. One object per
// ODrive board (shoulder, elbow). No ROS. Times are seconds of a clock that never jumps.
#pragma once

#include <cstdint>
#include <optional>

#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/codec/odrive.hpp"

namespace rover_sensors
{

using rover_can_bus::codec::AxisStatus;

// The values come from configs/can/boards.yaml (class odrive), so none is written here.
struct OdriveReadingConfig
{
  rover_can_bus::codec::Field heartbeat_error, heartbeat_state, heartbeat_result;
  uint32_t closed_loop_state = 0;  // axis_state of a ready axis
  uint32_t success_result = 0;     // procedure_result of a ready axis
  double heartbeat_timeout = 0.0;  // s, an older heartbeat does not make an axis ready
};

struct AxisReading
{
  AxisStatus status;
  bool ready = false;  // closed loop, no error, success, and heard recently
  bool heartbeat_lost = false;  // the heartbeat of a ready axis stopped
};

// Example: a heartbeat frame of the shoulder, then whether its joint may be commanded:
//   OdriveReadiness readiness(config);
//   const auto reading = readiness.heartbeat(frame.data, frame.length, now);
//   const bool ready = readiness.ready(now);
class OdriveReadiness
{
public:
  explicit OdriveReadiness(const OdriveReadingConfig & config)
  : config_(config) {}

  // A heartbeat. Nothing for a short or unreadable frame.
  std::optional<AxisReading> heartbeat(
    const rover_can_bus::codec::Data & data, int length,
    double now);

  // Once when the heartbeat of a ready axis has become too old.
  std::optional<AxisReading> check(double now);

  bool ready(double now) const;

private:
  OdriveReadingConfig config_;
  AxisStatus status_;
  std::optional<double> heard_;  // time of the last heartbeat
  bool was_ready_ = false;
};

}  // namespace rover_sensors
