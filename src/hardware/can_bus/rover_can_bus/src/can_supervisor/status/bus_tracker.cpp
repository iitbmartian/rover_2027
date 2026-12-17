// BusTracker: the age of the last health report and driver state of one bus.
#include "rover_can_bus/can_supervisor/status/bus_tracker.hpp"

#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

BusTracker::BusTracker(
  BusWatch watch, double manager_timeout, double state_timeout, double start,
  bool manager_expected)
: watch_(std::move(watch)), manager_timeout_(manager_timeout), state_timeout_(state_timeout),
  start_(start), manager_expected_(manager_expected)
{
}

void BusTracker::set_timeouts(double manager_timeout, double state_timeout)
{
  manager_timeout_ = manager_timeout;
  state_timeout_ = state_timeout;
}

double BusTracker::state_time() const
{
  return state_time_.value_or(-std::numeric_limits<double>::infinity());
}

void BusTracker::take_health(const HealthReading & reading, double now)
{
  health_ = reading;
  health_time_ = now;
}

void BusTracker::take_driver_state(const std::string & label, double now)
{
  state_ = label;
  state_time_ = now;
}

bool BusTracker::confirmed(double now) const
{
  if (!manager_expected_) {
    return true;
  }
  return manager_alive(now) && health_->driver_alive;
}

BusReading BusTracker::reading(
  double now, const std::string & note, const std::vector<Report> & reports) const
{
  const bool alive = manager_alive(now);
  BusReading found;
  found.bus = watch_.bus;
  found.interface = watch_.interface;
  found.driver_state = driver_state(now);
  found.manager = manager(now, alive);
  if (alive) {
    found.health = health_;
  }
  found.boards = watch_.boards;
  found.note = note;
  found.reports = reports;
  found.driver_node = watch_.driver;
  found.manager_node = watch_.manager;
  return found;
}

bool BusTracker::manager_alive(double now) const
{
  return health_time_.has_value() && now - *health_time_ <= manager_timeout_;
}

std::string BusTracker::manager(double now, bool alive) const
{
  if (!manager_expected_) {
    return "off";
  }
  if (alive) {
    return "alive";
  }
  return waiting(now, health_time_, manager_timeout_) ? "waiting" : "silent";
}

std::string BusTracker::driver_state(double now) const
{
  if (state_time_ && now - *state_time_ <= state_timeout_) {
    return state_;
  }
  return waiting(now, state_time_, state_timeout_) ? "waiting" : "no answer";
}

bool BusTracker::waiting(double now, const std::optional<double> & last, double timeout) const
{
  // nothing was ever heard, and the start is younger than the timeout
  return !last.has_value() && now - start_ <= timeout;
}

}  // namespace rover_can_bus::supervisor
