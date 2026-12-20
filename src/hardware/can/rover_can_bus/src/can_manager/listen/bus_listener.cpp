#include "rover_can_bus/can_manager/listen/bus_listener.hpp"

#include <algorithm>
#include <string>

#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/frame/socket_can.hpp"

namespace rover_can_bus
{
void BusListener::poll(double time, BusMonitor & monitor)
{
  if (!bus_) {
    if (time < next_open_) {
      return;
    }
    next_open_ = time + options_.reconnect_period;
    std::string why;
    bus_ = open_socket_can(socket_, why);  // receives only, nothing here calls send()
    if (!bus_) {
      const auto warn_ms = static_cast<int64_t>(options_.warn_period * 1000.0);
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), warn_ms, "%s", why.c_str());
      return;
    }
    RCLCPP_INFO(node_.get_logger(), "%s is open", socket_.channel.c_str());
  }
  for (int64_t i = 0; i < options_.batches_per_poll; ++i) {
    frames_.clear();
    const auto batch = static_cast<std::size_t>(options_.read_batch);
    if (!bus_->receive(frames_, batch, 0)) {
      RCLCPP_WARN(node_.get_logger(), "%s is lost", socket_.channel.c_str());
      bus_.reset();
      next_open_ = time + options_.reconnect_period;
      return;
    }
    const int64_t wall = system_ns();
    for (const Frame & frame : frames_) {
      const double waited = std::clamp((wall - frame.stamp_ns) * 1e-9, 0.0, options_.oldest_frame);
      monitor.frame(frame, steady_now() - waited);
    }
    if (frames_.size() < batch) {
      return;
    }
  }
}

}  // namespace rover_can_bus
