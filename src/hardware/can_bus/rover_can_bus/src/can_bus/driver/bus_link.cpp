#include "rover_can_bus/can_bus/driver/bus_link.hpp"

#include <utility>

namespace rover_can_bus
{

BusLink::BusLink(OpenBus factory, WarnHandler warn, std::chrono::nanoseconds reopen_wait)
: factory_(std::move(factory)), warn_(std::move(warn)), reopen_wait_(reopen_wait.count()) {}

std::shared_ptr<Link> BusLink::open()
{
  std::string why;
  auto bus = factory_(why);
  if (!bus) {
    if (why != open_error_) {  // once, not at every attempt
      open_error_ = why;
      warn_("cannot open the bus: " + why);
    }
    return nullptr;
  }
  open_error_.clear();
  return std::make_shared<Link>(std::move(bus));
}

std::shared_ptr<Link> BusLink::current() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return link_;
}

void BusLink::set(std::shared_ptr<Link> next)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (link_) {
      old_dropped_ += link_->bus->dropped();
      old_error_frames_ += link_->bus->error_frames();
    }
    link_.swap(next);
  }
  changed_.notify_all();
}

bool BusLink::connected() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return link_ && !link_->lost;
}

std::shared_ptr<Link> BusLink::usable_or_wait()
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!link_ || link_->lost) {
    changed_.wait_for(lock, std::chrono::nanoseconds(reopen_wait_.load()));
    return nullptr;
  }
  return link_;
}

void BusLink::wait(std::chrono::nanoseconds tick, const std::atomic<bool> & running)
{
  std::unique_lock<std::mutex> lock(mutex_);
  changed_.wait_for(lock, tick, [&running] {return !running;});
}

void BusLink::fill(DriverStats & stats) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  stats.kernel_dropped = old_dropped_;
  stats.error_frames = old_error_frames_;
  if (link_) {
    stats.kernel_dropped += link_->bus->dropped();
    stats.error_frames += link_->bus->error_frames();
    stats.connected = !link_->lost;
    stats.bus_off = link_->bus->bus_off();
  }
}

}  // namespace rover_can_bus
