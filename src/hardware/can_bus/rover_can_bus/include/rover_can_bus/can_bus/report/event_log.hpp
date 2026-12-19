// The last events of a driver, kept in a ring.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace rover_can_bus
{

struct LoggedEvent
{
  int64_t time_ns = 0;   // steady clock, of the newest time it happened
  std::string text;
  uint64_t times = 1;    // how often in a row it happened
};

// Keeps the newest `capacity` events. An event that repeats the newest one only counts up, so a
// refusal that comes every few milliseconds takes one place. Any thread may add and read.
//
// Example:
//   EventLog log(50);
//   log.add("bus lost", steady_ns());
//   log.add("bus reopened", steady_ns());
//   const std::vector<LoggedEvent> events = log.recent();  // oldest first
class EventLog
{
public:
  explicit EventLog(std::size_t capacity)
  : capacity_(capacity) {}

  // Takes the oldest events out when the new size is smaller.
  void set_capacity(std::size_t capacity);

  void add(const std::string & text, int64_t now_ns);

  // Tells "bus off" when the controller goes bus-off and "bus off cleared" when it recovers; says
  // nothing while the state stays.
  void note_bus_off(bool bus_off, int64_t now_ns);

  std::vector<LoggedEvent> recent() const;

private:
  mutable std::mutex mutex_;
  std::size_t capacity_;
  std::deque<LoggedEvent> events_;
  bool bus_off_ = false;
};

}  // namespace rover_can_bus
