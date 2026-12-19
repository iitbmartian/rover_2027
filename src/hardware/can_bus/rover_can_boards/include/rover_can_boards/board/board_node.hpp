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
//
// Bench: hw/<board>/bench_command (same message) wins over hw/<board>/command (CommandPriority).
// The first Bench command takes the board; mobility's commands are dropped until the Bench sends
// hw/<board>/bench_release, its publisher goes away (checked every second) or the brake engages.
// A Bench command passes while the brake is engaged. A brake that engages during a Bench run
// stops it, hands the board back and refuses the Bench until it sends a zero command.
//
// Live parameters: BoardParameterTable gives every parameter a kind. A live value acts at once
// (diagnostics_rate, health_period, heartbeat.period, heartbeat.timeout, restart_delay, the trace
// and the size of the event ring). A change of any other value restarts the node's parts once,
// restart_delay after the first change of a burst: the node sends the class's safe frames (the
// stop), rebuilds the subscriptions, publishers, service, timers, codec rules and heartbeat from
// the new values, and then holds every command back, answering it with the safe frames, until a
// zero command arrives (all duties 0 for an STM32 board, velocity 0 for an ODrive axis). A value
// the rebuild cannot use is logged and the old parts keep running, also held back. Each restart is
// logged on the node's logger and in the event ring.
//
// Debugging: each part logs under a child logger (`<node>.rx`, `.tx`, `.heartbeat`, `.brake`,
// `.command`); the service dump_service answers with the node's state as text (BoardDump); the
// parameters trace.direction and trace.throttle log the frames with their fields (BoardTrace) and
// event_log_size sizes the ring of recent events (BoardEvents).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_boards/board/board_counts.hpp"
#include "rover_can_boards/board/board_diagnostics.hpp"
#include "rover_can_boards/board/board_parameters.hpp"
#include "rover_can_boards/board/command_priority.hpp"
#include "rover_can_boards/codec/frame_decoder.hpp"
#include "rover_can_boards/codec/frame_encoder.hpp"
#include "rover_can_boards/codec/safe_frames.hpp"
#include "rover_can_boards/debug/board_events.hpp"
#include "rover_can_boards/debug/board_trace.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_boards/heartbeat/heartbeat_source.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_msgs/msg/board_heartbeat.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"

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
  void on_bench_command(const Command & command);
  void on_bench_release();
  void on_bench_watch();
  void hand_back(const char * why);
  void pass(const Command & command);
  void on_brake(bool engaged);
  void on_heartbeat();
  void on_report();
  void on_diagnostics();
  void send(const EncodedFrame & frame, const Command * command);
  void send_safe_frames(uint64_t & counted);
  void publish_health(bool always);
  static void check_names(const BoardSettings & settings);
  void create_parts();
  void start_timer(
    rclcpp::TimerBase::SharedPtr & timer, double seconds, std::function<void()> callback);
  void restart();
  rover_msgs::msg::BoardHeartbeat health_message(const HeartbeatReport & report) const;

  void apply_live(const std::string & name, const rclcpp::ParameterValue & value);
  void trace_rx(const rover_msgs::msg::CanFrame & frame);
  void trace_tx(
    const std::string & name, uint8_t type, uint8_t length, const rover_can_bus::codec::Data & data,
    const Command * command);
  std::string unit_of(
    const std::vector<FrameRule> & rules, const std::string & frame, const std::string & field)
  const;
  std::string dump_text() const;

  BoardParameters parameters_;
  BoardSettings settings_;
  rclcpp::Logger rx_log_;
  rclcpp::Logger tx_log_;
  rclcpp::Logger heartbeat_log_;
  rclcpp::Logger brake_log_;
  rclcpp::Logger command_log_;
  BoardTrace trace_;
  BoardEvents events_;
  std::unique_ptr<rover_can_bus::LiveParameters> live_;
  HeartbeatCheck check_;
  HeartbeatSource source_;
  FrameDecoder decoder_;
  FrameEncoder encoder_;
  SafeFrames safe_;
  State state_;
  std::vector<FieldUnit> units_;
  BoardCounts counts_;
  bool brake_ = false;
  bool waiting_for_zero_ = false;
  CommandPriority priority_;
  bool published_ready_ = false;
  std::string published_reason_;
  bool published_any_ = false;

  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr rx_;
  typename rclcpp::Subscription<Command>::SharedPtr command_;
  typename rclcpp::Subscription<Command>::SharedPtr bench_command_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr bench_release_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr brake_live_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr brake_latched_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  typename rclcpp::Publisher<State>::SharedPtr state_pub_;
  rclcpp::Publisher<rover_msgs::msg::BoardHeartbeat>::SharedPtr health_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr dump_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr bench_watch_timer_;
};

}  // namespace rover_can_boards
