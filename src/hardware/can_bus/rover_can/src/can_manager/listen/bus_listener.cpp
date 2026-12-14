#include "rover_can/can_manager/listen/bus_listener.hpp"

#include <algorithm>
#include <string>

#include "rover_can/can_manager/manager_time.hpp"
#include "rover_can/frame/socket_can.hpp"

namespace rover_can
{
namespace
{

constexpr int kReadBatch = 64;
constexpr int kBatchesPerPoll = 100;  // a flooded bus must not keep the node from its other work
constexpr double kOldestFrame = 1.0;  // s a frame may have waited in the socket, for its time
constexpr int kWarnPeriodMs = 5000;

}  // namespace

void BusListener::poll(double time, BusMonitor & monitor)
{
  if (!bus_) {
    if (time < next_open_) {
      return;
    }
    next_open_ = time + reconnect_period_;
    std::string why;
    bus_ = open_socket_can(socket_, why);  // receives only, nothing here calls send()
    if (!bus_) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), kWarnPeriodMs, "%s", why.c_str());
      return;
    }
    RCLCPP_INFO(node_.get_logger(), "%s is open", socket_.channel.c_str());
  }
  for (int i = 0; i < kBatchesPerPoll; ++i) {
    frames_.clear();
    if (!bus_->receive(frames_, kReadBatch, 0)) {
      RCLCPP_WARN(node_.get_logger(), "%s is lost", socket_.channel.c_str());
      bus_.reset();
      next_open_ = time + reconnect_period_;
      return;
    }
    const int64_t wall = system_ns();
    for (const Frame & frame : frames_) {
      const double waited = std::clamp((wall - frame.stamp_ns) * 1e-9, 0.0, kOldestFrame);
      monitor.frame(frame, steady_now() - waited);
    }
    if (frames_.size() < static_cast<std::size_t>(kReadBatch)) {
      return;
    }
  }
}

}  // namespace rover_can
