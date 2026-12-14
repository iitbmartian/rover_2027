// The manager's own socket on the bus: it opens it, reopens it when lost and reads every frame into
// the BusMonitor. It only receives, nothing here calls send(). Needs rclcpp for its log.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_manager/health/bus_monitor.hpp"
#include "rover_can_bus/frame/bus.hpp"

namespace rover_can_bus
{

// The values of a BusListener, all from the manager's parameters (configs/can/manager.yaml).
struct ListenOptions
{
  double reconnect_period{};  // s between attempts to open the bus
  int64_t read_batch{};       // most frames taken in one read
  int64_t batches_per_poll{};  // most reads in one poll
  double oldest_frame{};      // s a frame may have waited in the socket, for its time
  double warn_period{};       // s between two repeats of the warning about the bus
};

// Reads at most batches_per_poll batches per poll, so that a flooded bus cannot keep the node from
// its other work, and gives each frame the time it was seen, at most oldest_frame before now.
//
// Example (inside the node's poll timer):
//   BusListener listener(*this, settings.socket, settings.listen);
//   listener.poll(steady_now(), monitor);
//   const bool connected = listener.bus() != nullptr;
class BusListener
{
public:
  BusListener(rclcpp::Node & node, const SocketOptions & socket, const ListenOptions & options)
  : node_(node), socket_(socket), options_(options) {}

  // time: steady seconds. Opens the bus when it is due, then reads what is waiting.
  void poll(double time, BusMonitor & monitor);

  // The open bus, nullptr when it is not open.
  const Bus * bus() const {return bus_.get();}
  const std::string & channel() const {return socket_.channel;}

  // s between two repeats of the warning about the bus, from the next warning on.
  void set_warn_period(double seconds) {options_.warn_period = seconds;}

private:
  rclcpp::Node & node_;
  const SocketOptions socket_;
  ListenOptions options_;
  std::unique_ptr<Bus> bus_;
  std::vector<Frame> frames_;
  double next_open_ = 0.0;
};

}  // namespace rover_can_bus
