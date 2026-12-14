#include "rover_can_bus/can_bus/topics/board_topics.hpp"

#include <algorithm>
#include <utility>

#include "rover_can_bus/can_bus/threads/steady_time.hpp"

namespace rover_can_bus
{

using CanFrame = rover_msgs::msg::CanFrame;

BoardTopics::BoardTopics(
  rclcpp_lifecycle::LifecycleNode & node, const DriverSettings & settings,
  const std::vector<DeviceSpec> & devices, const std::vector<uint16_t> & node_ids,
  Heartbeats * heartbeats, FrameTrace * trace, TxHandler on_tx)
: id_shift_(static_cast<int>(settings.id_shift)), heartbeats_(heartbeats), trace_(trace)
{
  const auto rx_qos = rclcpp::QoS(rclcpp::KeepLast(settings.rx_depth)).reliable();
  by_node_.fill(nullptr);
  for (std::size_t i = 0; i < devices.size(); ++i) {
    auto board = std::make_unique<Board>();
    board->name = devices[i].name;
    board->node_id = node_ids[i];
    board->publisher = rclcpp::create_publisher<CanFrame>(
      node, topic_of(settings.rx_topic, board->name), rx_qos);
    Board * raw = board.get();
    board->subscription = node.create_subscription<CanFrame>(
      topic_of(settings.tx_topic, board->name),
      rclcpp::QoS(rclcpp::KeepLast(devices[i].tx_depth)).reliable(),
      [on_tx, raw](CanFrame::ConstSharedPtr msg) {on_tx(*raw, *msg);});
    by_node_[board->node_id] = raw;
    boards_.push_back(std::move(board));
  }
}

void BoardTopics::on_rx(const Frame & frame)
{
  Board * board = by_node_[id_node(frame.id, id_shift_)];
  if (board == nullptr) {
    return;  // not one of our boards
  }
  const int64_t now_ns = steady_ns();
  board->count.fetch_add(1, std::memory_order_relaxed);
  board->last_ns.store(now_ns, std::memory_order_relaxed);
  if (heartbeats_) {
    heartbeats_->heard(board->node_id, id_type(frame.id, id_shift_), now_ns);
  }
  if (trace_) {
    trace_->rx(board->name, frame, now_ns);
  }

  auto msg = std::make_unique<CanFrame>();  // handed over, not copied, within one process
  msg->header.stamp = rclcpp::Time(frame.stamp_ns);
  msg->node_id = id_node(frame.id, id_shift_);
  msg->type = id_type(frame.id, id_shift_);
  msg->length = static_cast<uint8_t>(std::min<std::size_t>(frame.length, kMaxData));
  std::copy_n(frame.data.begin(), msg->length, msg->data.begin());
  board->publisher->publish(std::move(msg));
}

void BoardTopics::reset_counts()
{
  for (auto & board : boards_) {
    board->count = 0;
    board->last_ns = 0;
    board->reported = 0;
  }
}

}  // namespace rover_can_bus
