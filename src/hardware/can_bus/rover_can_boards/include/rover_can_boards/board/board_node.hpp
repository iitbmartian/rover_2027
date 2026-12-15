// The node of one board. One node per board, one process each; the board and everything it does
// come from parameters (BoardParameters). `Fields` is the table of the message pair of the board's
// class (Stm32Fields, OdriveFields).
//
// Heartbeat: it asks the board with a request on can/<board>/tx at heartbeat.period, reads the
// replies on can/<board>/rx, and publishes the verdict (rover_msgs/BoardHeartbeat) on
// hw/<board>/health: at each reply, when the verdict changes, and every health_period. A board that
// sends its heartbeat unasked has no request and no timer.
//
// State: every data frame of rx_frames is decoded into the newest state of the board and published
// on hw/<board>/state, with the frame's own scale.
//
// Command: with accept_commands, hw/<board>/command is encoded into the frames of tx_frames and
// sent at once. While safety/brake is engaged the node sends the class's safe frames instead, once
// when the brake engages and for each command.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_boards/board/board_diagnostics.hpp"
#include "rover_can_boards/board/board_parameters.hpp"
#include "rover_can_boards/codec/frame_decoder.hpp"
#include "rover_can_boards/codec/frame_encoder.hpp"
#include "rover_can_boards/codec/safe_frames.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_boards/heartbeat/heartbeat_source.hpp"
#include "rover_msgs/msg/board_heartbeat.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rover_can_boards
{

// Example (a program's main, see Stm32BoardNode):
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<rover_can_boards::Stm32BoardNode>(rclcpp::NodeOptions()));
template<typename Fields>
class BoardNode : public rclcpp::Node
{
public:
  // The launch gives the node its name, <board>_board.
  explicit BoardNode(const rclcpp::NodeOptions & options);

private:
  using State = typename Fields::State;
  using Command = typename Fields::Command;

  void on_frame(const rover_msgs::msg::CanFrame & frame);
  void on_reply(const rover_msgs::msg::CanFrame & frame);
  void on_data(const rover_msgs::msg::CanFrame & frame);
  void on_command(const Command & command);
  void on_brake(bool engaged);
  void on_heartbeat();
  void on_report();
  void on_diagnostics();
  void send(const EncodedFrame & frame);
  void send_safe_frames();
  void publish_health(bool always);
  void check_names() const;
  rover_msgs::msg::BoardHeartbeat health_message(const HeartbeatReport & report) const;

  BoardParameters parameters_;
  const BoardSettings & settings_;
  HeartbeatCheck check_;
  HeartbeatSource source_;
  FrameDecoder decoder_;
  FrameEncoder encoder_;
  SafeFrames safe_;
  State state_;
  std::vector<FieldUnit> units_;
  BoardCounts counts_;
  bool brake_ = false;
  bool published_ready_ = false;
  std::string published_reason_;
  bool published_any_ = false;

  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr rx_;
  typename rclcpp::Subscription<Command>::SharedPtr command_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr brake_live_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr brake_latched_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  typename rclcpp::Publisher<State>::SharedPtr state_pub_;
  rclcpp::Publisher<rover_msgs::msg::BoardHeartbeat>::SharedPtr health_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_can_boards
