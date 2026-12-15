// The sending side of the boards of one node: a tx topic and a diagnostics entry for each board, the
// heartbeat numbers each is sent, and the count of refused commands. The replies are not read here:
// can_manager of rover_can judges them and reports each board's health.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/heartbeat_source.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"

namespace rover_actuators
{

// A board a node sends to: its name in topics and diagnostics, and its node id on the bus.
struct Board
{
  std::string name;
  uint8_t node_id = 0;
};

// A frame for the board at index `board` of the node's boards.
struct BoardFrame
{
  std::size_t board = 0;
  OutFrame frame;
};

using Frames = std::vector<BoardFrame>;

// The frames of a shape that serves one board: an empty optional stays empty.
inline std::optional<Frames> alone(const std::optional<OutFrame> & frame)
{
  if (!frame) {
    return std::nullopt;
  }
  return Frames{{0, *frame}};
}

// The one board of a node of class wrist, base or gripper: parameters device and node_id (0 to the
// largest id of the bus).
inline std::vector<Board> single_board(const RequiredParams & required)
{
  const std::string device = codec::device_param(required.node());
  return {{device, static_cast<uint8_t>(required.integer("node_id", 0, required.node_id_max()))}};
}

// Example: the board of a node with parameter device set to wrist, node id 9:
//   const RequiredParams required(*this, "wrist");
//   BoardSender link(*this, required, single_board(required));   // can/wrist/tx, diagnostics
//   link.start();                                                 // the heartbeat begins
//   link.send(*motor_pair_command(layout, 0.5, 0.0));
// A node of several boards gives them all: the heartbeat numbers of board i are the drawn pair plus i,
// and send(i, frame) goes to the tx topic of board i. The heartbeat frame (type, length, fields), its
// period and value_max and the tx_depth have no default: configs/ and the settings files give them,
// and a missing one stops the node with its name.
class BoardSender
{
public:
  // The board's index, then its status: more values, or a worse level.
  using Status = std::function<void (std::size_t, diagnostic_msgs::msg::DiagnosticStatus &)>;

  // Declares heartbeat.*, diagnostics_topic, diagnostics_rate, tx_topic and tx_depth. value_max plus
  // the number of boards less one has to fit the heartbeat fields.
  BoardSender(rclcpp::Node & node, const RequiredParams & required, std::vector<Board> boards)
  : node_(node), boards_(std::move(boards))
  {
    if (boards_.empty()) {
      throw std::invalid_argument("a node needs at least one board");
    }
    beat_ = required.message("heartbeat", {"first", "second"});
    period_ = required.seconds("heartbeat.period", true);
    const int value_max = static_cast<int>(required.integer("heartbeat.value_max", 0, 1 << 20));
    const double top = value_max + static_cast<double>(boards_.size()) - 1.0;
    if (!codec::write(beat_, {top, top})) {
      throw std::invalid_argument("parameter heartbeat.value_max does not fit in the heartbeat");
    }
    source_ = std::make_unique<HeartbeatSource>(value_max, std::random_device{}());
    std::vector<std::string> names;
    for (const auto & board : boards_) {
      names.push_back(board.name);
    }
    diagnostics_ = std::make_unique<codec::DecoderDiagnostics>(node, names);
    diagnostics_->extra(
      [this](std::size_t board, diagnostic_msgs::msg::DiagnosticStatus & status) {
        report(board, status);
      });
    const auto pattern = node.declare_parameter<std::string>("tx_topic", "can/{device}/tx");
    const auto qos = required.depth("tx_depth");
    for (const auto & board : boards_) {
      tx_.push_back(
        node.create_publisher<rover_msgs::msg::CanFrame>(
          codec::device_topic(pattern, board.name), qos));
    }
  }

  BoardSender(const BoardSender &) = delete;
  BoardSender & operator=(const BoardSender &) = delete;

  // Starts the heartbeat.
  void start()
  {
    if (period_ > 0.0) {
      timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(period_), [this]() {beat();});
    }
  }

  // Whether a heartbeat is sent at all: its period is above zero.
  bool beating() const {return period_ > 0.0;}

  std::size_t boards() const {return boards_.size();}

  uint8_t node_id(std::size_t board = 0) const {return boards_.at(board).node_id;}

  // The board's name, as in its topics and diagnostics.
  const std::string & name(std::size_t board = 0) const {return boards_.at(board).name;}

  void send(const OutFrame & frame) {send(std::size_t{0}, frame);}

  void send(std::size_t board, const OutFrame & frame)
  {
    tx_.at(board)->publish(can_message(frame, node_.now()));
  }

  // A frame without data of its own, e.g. a start message, to the board at index `board`.
  void send(uint8_t type, uint8_t length, std::size_t board = 0)
  {
    send(board, OutFrame{{boards_.at(board).node_id, type, length}, {}});
  }

  // While paused no heartbeat is sent.
  void pause(bool paused) {paused_ = paused;}

  void status(Status more) {more_ = std::move(more);}
  codec::DecodeCounts & counts(std::size_t board = 0) {return diagnostics_->board(board);}

  // A command that no board was sent: counted for every board.
  void refuse()
  {
    for (std::size_t i = 0; i < boards_.size(); ++i) {
      ++counts(i).refused;
    }
  }

private:
  void beat()
  {
    if (paused_) {
      return;
    }
    source_->next();
    for (std::size_t i = 0; i < boards_.size(); ++i) {
      const auto [first, second] = source_->of(i);
      const auto data = codec::write(beat_, {first, second});  // value_max was checked to fit
      send(i, OutFrame{{boards_[i].node_id, beat_.type, beat_.length}, *data});
    }
  }

  void report(std::size_t board, diagnostic_msgs::msg::DiagnosticStatus & status)
  {
    codec::add_value(status, "heartbeat", period_ <= 0.0 ? "off" : paused_ ? "paused" : "sending");
    if (more_) {
      more_(board, status);
    }
  }

  rclcpp::Node & node_;
  std::vector<Board> boards_;
  codec::Message beat_;
  double period_ = 0.0;
  bool paused_ = false;
  std::unique_ptr<HeartbeatSource> source_;
  Status more_;
  std::unique_ptr<codec::DecoderDiagnostics> diagnostics_;
  std::vector<rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr> tx_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators
