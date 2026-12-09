// Shoulder and elbow ODrives, the reading side: the heartbeat decoded and whether an axis is ready.
// No ROS. Times are seconds of a clock that never jumps.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "rover_can/codec/codec.hpp"
#include "rover_can/codec/odrive.hpp"

namespace rover_sensors
{

using rover_can::codec::AxisStatus;
using rover_can::codec::kAxes;

// The values come from configs/can/classes/odrive.yaml, so none is written here but the axes.
struct OdriveReadingConfig
{
  std::array<bool, kAxes> active{true, true};
  rover_can::codec::Field heartbeat_error, heartbeat_state, heartbeat_result;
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

// Example: a heartbeat frame of the shoulder (axis 0), then whether its arm may be commanded:
//   OdriveReadiness readiness(config);
//   const auto reading = readiness.heartbeat(0, frame.data, frame.length, now);
//   const bool ready = readiness.ready(0, now);
class OdriveReadiness
{
public:
  explicit OdriveReadiness(const OdriveReadingConfig & config)
  : config_(config) {}

  // A heartbeat of axis. Nothing for a short or unreadable frame, or an inactive axis.
  std::optional<AxisReading> heartbeat(
    std::size_t axis, const rover_can::codec::Data & data, int length, double now);

  // Once when the heartbeat of a ready axis has become too old.
  std::optional<AxisReading> check(std::size_t axis, double now);

  bool ready(std::size_t axis, double now) const;

private:
  struct Axis
  {
    AxisStatus status;
    std::optional<double> heard;  // time of the last heartbeat
    bool was_ready = false;
  };

  OdriveReadingConfig config_;
  std::array<Axis, kAxes> axes_;
};

}  // namespace rover_sensors
