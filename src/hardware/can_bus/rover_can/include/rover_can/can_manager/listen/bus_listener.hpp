// The manager's own socket on the bus: it opens it, reopens it when lost and reads every frame into
// the BusMonitor. It only receives, nothing here calls send(). Needs rclcpp for its log.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/can_manager/health/bus_monitor.hpp"
#include "rover_can/frame/bus.hpp"

namespace rover_can
{

// Reads at most kBatchesPerPoll batches per poll, so that a flooded bus cannot keep the node from
// its other work, and gives each frame the time it was seen, at most a second before now.
//
// Example (inside the node's poll timer):
//   BusListener listener(*this, settings.socket, settings.reconnect_period);
//   listener.poll(steady_now(), monitor);
//   const bool connected = listener.bus() != nullptr;
class BusListener
{
public:
  BusListener(rclcpp::Node & node, const SocketOptions & socket, double reconnect_period)
  : node_(node), socket_(socket), reconnect_period_(reconnect_period) {}

  // time: steady seconds. Opens the bus when it is due, then reads what is waiting.
  void poll(double time, BusMonitor & monitor);

  // The open bus, nullptr when it is not open.
  const Bus * bus() const {return bus_.get();}
  const std::string & channel() const {return socket_.channel;}

private:
  rclcpp::Node & node_;
  const SocketOptions socket_;
  const double reconnect_period_;
  std::unique_ptr<Bus> bus_;
  std::vector<Frame> frames_;
  double next_open_ = 0.0;
};

}  // namespace rover_can
