#include "rover_can_bus/can_bus/report/event_log.hpp"

#include <mutex>
#include <string>
#include <vector>

namespace rover_can_bus
{

void EventLog::set_capacity(std::size_t capacity)
{
  std::lock_guard<std::mutex> lock(mutex_);
  capacity_ = capacity;
  while (events_.size() > capacity_) {
    events_.pop_front();
  }
}

void EventLog::add(const std::string & text, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!events_.empty() && events_.back().text == text) {
    ++events_.back().times;
    events_.back().time_ns = now_ns;
    return;
  }
  events_.push_back(LoggedEvent{now_ns, text, 1});
  while (events_.size() > capacity_) {
    events_.pop_front();
  }
}

void EventLog::note_bus_off(bool bus_off, int64_t now_ns)
{
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    changed = bus_off != bus_off_;
    bus_off_ = bus_off;
  }
  if (changed) {
    add(bus_off ? "bus off" : "bus off cleared", now_ns);
  }
}

std::vector<LoggedEvent> EventLog::recent() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return std::vector<LoggedEvent>(events_.begin(), events_.end());
}

}  // namespace rover_can_bus
