// DoctorHints: what to do about each kind of failure the doctor finds.
#pragma once

#include <string>

namespace rover_can_bus::doctor
{

/// The command that starts the whole CAN system.
constexpr char kStartCommand[] = "ros2 launch rover_can_bus can.launch.py";

/// The hint of each finding, with its one {placeholder} filled. Holds no state.
/**
 * \code{.cpp}
 * using rover_can_bus::doctor::DoctorHints;
 * EXPECT_EQ(DoctorHints::of("driver stopped", "can1"), "rover can start --bus can1");
 * EXPECT_EQ(DoctorHints::of("no such finding"), "");
 * \endcode
 */
class DoctorHints
{
public:
  /// The hint for `key` with its {bus}, {manager} or {driver} replaced by `fill`; empty for an
  /// unknown key. Keys: lost, unhealthy, no heartbeat sender, unknown, bus off, not connected,
  /// no diagnostics, manager silent, driver stopped, driver gone, unknown ids, under-voltage.
  static std::string of(const std::string & key, const std::string & fill = "");
};

}  // namespace rover_can_bus::doctor
