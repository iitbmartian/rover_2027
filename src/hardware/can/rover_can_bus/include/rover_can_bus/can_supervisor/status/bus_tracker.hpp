// BusTracker: what one bus shows at a time, from the last CanHealth and the last driver state.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Remembers the last health report and driver state of one bus and judges their age.
/**
 * A report older than `manager_timeout` means a silent manager, a state older than
 * `state_timeout` a driver that does not answer. Times are seconds of any steady clock, passed in.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch watch;
 * watch.bus = "can0";
 * rover_can_bus::supervisor::BusTracker tracker(watch, 3.0, 2.0, 0.0, true);
 * tracker.take_driver_state("active", 1.0);
 * EXPECT_EQ(tracker.reading(1.5).driver_state, "active");
 * EXPECT_EQ(tracker.reading(1.5).manager, "waiting");
 * \endcode
 */
class BusTracker
{
public:
  /// Timeouts in s; `start` is when watching began; without `manager_expected` none is waited for.
  BusTracker(
    BusWatch watch, double manager_timeout, double state_timeout, double start,
    bool manager_expected);

  /// New timeouts in s; the report and the state already held are judged by them from now on.
  void set_timeouts(double manager_timeout, double state_timeout);

  /// When the driver last answered, minus infinity before the first answer.
  double state_time() const;

  /// A CanHealth of the manager, as a HealthReading, arrived.
  void take_health(const HealthReading & reading, double now);

  /// The driver answered GetState with this lifecycle label.
  void take_driver_state(const std::string & label, double now);

  /// True when the manager hears the driver, or no manager is expected.
  bool confirmed(double now) const;

  /// The BusReading at `now`, with the keeper's note and the collectors' reports.
  BusReading reading(
    double now, const std::string & note = "", const std::vector<Report> & reports = {}) const;

private:
  bool manager_alive(double now) const;
  std::string manager(double now, bool alive) const;
  std::string driver_state(double now) const;
  bool waiting(double now, const std::optional<double> & last, double timeout) const;

  BusWatch watch_;
  double manager_timeout_;
  double state_timeout_;
  double start_;
  bool manager_expected_;
  std::optional<HealthReading> health_;
  std::optional<double> health_time_;
  std::string state_;
  std::optional<double> state_time_;
};

}  // namespace rover_can_bus::supervisor
