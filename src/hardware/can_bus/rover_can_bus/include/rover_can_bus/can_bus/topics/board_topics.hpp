// The ROS topics of each board: a publisher for the frames received from it and a subscription for
// the frames to send to it. Needs rclcpp.
#pragma once

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_can_bus/board_rules/board_specs.hpp"
#include "rover_can_bus/can_bus/bus_settings.hpp"
#include "rover_can_bus/can_bus/heartbeat/heartbeats.hpp"
#include "rover_can_bus/can_bus/report/frame_trace.hpp"
#include "rover_can_bus/frame/frame.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_can_bus
{

// One board on the bus, its topics and what the receive thread counted for it.
struct Board
{
  std::string name;
  uint8_t node_id = 0;
  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr subscription;  // its tx topic
  // not a lifecycle publisher: rclcpp_lifecycle keeps those for good, one more at every
  // configure. Only the driver publishes on it, and the driver runs only while the node is
  // active.
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr publisher;
  std::atomic<uint64_t> count{0};   // frames, written by the receive thread
  std::atomic<int64_t> last_ns{0};  // steady time of the newest frame
  uint64_t reported = 0;            // count at the last diagnostics
};

// The boards of a driver node. Fixed while a driver exists, so the receive thread reads them
// without a lock.
//
// Example (inside the node, at configure):
//   topics_ = std::make_unique<BoardTopics>(
//     *this, settings, devices, map.node_ids(), heartbeats.get(), trace.get(),
//     [this](const Board & board, const CanFrame & msg) {on_tx(board, msg);});
//   // in the driver's frame callback:
//   topics_->on_rx(frame);
class BoardTopics
{
public:
  using TxHandler = std::function<void(const Board &, const rover_msgs::msg::CanFrame &)>;

  // node_ids: one per device, in the order of the devices. heartbeats and trace may be null.
  BoardTopics(
    rclcpp_lifecycle::LifecycleNode & node, const DriverSettings & settings,
    const std::vector<DeviceSpec> & devices, const std::vector<uint16_t> & node_ids,
    Heartbeats * heartbeats, FrameTrace * trace, TxHandler on_tx);

  // The board of this node id on the bus, nullptr when it is not one of ours.
  const Board * board_of(uint8_t node_id) const {return by_node_[node_id];}

  // The driver's receive thread: counts the frame, traces it and publishes it on the board's rx
  // topic. Must
  // not take the node's mutex: stopping the driver holds it and joins that thread.
  void on_rx(const Frame & frame);

  const std::vector<std::unique_ptr<Board>> & boards() const {return boards_;}

  // Counters and timestamps back to zero, at the start of a driver.
  void reset_counts();

private:
  const int id_shift_;
  Heartbeats * heartbeats_;  // heard() is the receive thread's, due() the timer's
  FrameTrace * trace_;
  std::vector<std::unique_ptr<Board>> boards_;
  std::array<Board *, 256> by_node_{};
};

}  // namespace rover_can_bus
