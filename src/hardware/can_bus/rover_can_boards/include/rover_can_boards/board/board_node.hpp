// The node of one board: its heartbeat and health. One node per board, one process each; the
// board and everything it does come from parameters (BoardParameters).
//
// It asks the board with a heartbeat request on can/<board>/tx at heartbeat.period, reads the
// replies on can/<board>/rx, and publishes the verdict (rover_msgs/BoardHeartbeat) on
// hw/<board>/health: at each reply, when the verdict changes, and every health_period. A board that
// sends its heartbeat unasked has no request and no timer. Decoding and encoding of the board's
// data frames are not done here yet.
#pragma once

#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_boards/board/board_diagnostics.hpp"
#include "rover_can_boards/board/board_parameters.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_boards/heartbeat/heartbeat_source.hpp"
#include "rover_msgs/msg/board_heartbeat.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_can_boards
{

// Example (a program's main, see Stm32BoardNode):
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<rover_can_boards::Stm32BoardNode>(rclcpp::NodeOptions()));
class BoardNode : public rclcpp::Node
{
public:
  // `kind` names the message pair of the program (stm32, odrive) in the diagnostics. The launch
  // gives the node its name, <board>_board.
  BoardNode(const std::string & kind, const rclcpp::NodeOptions & options);

private:
  void on_frame(const rover_msgs::msg::CanFrame & frame);
  void on_heartbeat();
  void on_report();
  void on_diagnostics();
  void publish_health(bool always);
  rover_msgs::msg::BoardHeartbeat health_message(const HeartbeatReport & report) const;

  const std::string kind_;
  BoardParameters parameters_;
  const BoardSettings & settings_;
  HeartbeatCheck check_;
  HeartbeatSource source_;
  BoardCounts counts_;
  bool published_ready_ = false;
  std::string published_reason_;
  bool published_any_ = false;

  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr rx_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  rclcpp::Publisher<rover_msgs::msg::BoardHeartbeat>::SharedPtr health_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_can_boards
