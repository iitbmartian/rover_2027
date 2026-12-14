// The reading side of CAN boards: their rx topics, the counts of their frames and their diagnostics
// entries. Whether a board answers the heartbeat is not judged here, can_manager of rover_can_bus
// reports that. Header only: it needs rclcpp, which the logic library of the package has none of.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_can_bus/codec/decoder_diagnostics.hpp"
#include "rover_can_bus/codec/wheels.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_sensors
{

namespace codec = rover_can_bus::codec;

// One subscription for each board, one diagnostics status for each board. A fault in one board's
// frames disables that board only: the others, and the driver, go on.
//
// Example: in a sensor node whose parameter device is wrist, with one reading type 2:
//   BoardReader board_(*this);                     // can/wrist/rx, diagnostics entry
//   board_.start({2}, [this](std::size_t, const CanFrame & frame) -> std::optional<bool> {
//     return frame.type == 2 ? std::optional<bool>(publish(frame)) : std::nullopt;
//   });
class BoardReader
{
public:
  // A frame of board number `board`: nullopt for a type the node does not read, else whether it
  // could be used. An exception disables the board.
  using Handler =
    std::function<std::optional<bool>(std::size_t, const rover_msgs::msg::CanFrame &)>;
  using Status = std::function<void (std::size_t, diagnostic_msgs::msg::DiagnosticStatus &)>;

  // The one board named by parameter device. Declares device, diagnostics_topic and
  // diagnostics_rate.
  explicit BoardReader(rclcpp::Node & node)
  : BoardReader(node, std::vector<std::string>{codec::device_param(node)}) {}

  // The boards of devices, in the order of the board numbers. Declares diagnostics_topic and
  // diagnostics_rate.
  BoardReader(rclcpp::Node & node, std::vector<std::string> devices)
  : node_(node), devices_(std::move(devices)), diagnostics_(node, devices_),
    errors_(devices_.size())
  {
    diagnostics_.extra(
      [this](std::size_t board, diagnostic_msgs::msg::DiagnosticStatus & status) {
        if (!errors_[board].empty()) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          status.message = "disabled: " + errors_[board];
        } else if (more_) {
          more_(board, status);
        }
      });
  }

  // Declares rx_topic and rx_depth and reads the boards' frames. read_types: what the handler
  // reads, all different. {device}, {w} and {W} in rx_topic are the board.
  void start(const std::vector<uint8_t> & read_types, Handler handler)
  {
    for (std::size_t i = 0; i < read_types.size(); ++i) {
      for (std::size_t j = i + 1; j < read_types.size(); ++j) {
        if (read_types[i] == read_types[j]) {
          throw std::invalid_argument("the types of the received frames must differ");
        }
      }
    }
    handler_ = std::move(handler);
    const auto pattern = node_.declare_parameter<std::string>("rx_topic", "can/{device}/rx");
    const auto qos = codec::depth_param(node_, "rx_depth", 1000);
    for (std::size_t board = 0; board < devices_.size(); ++board) {
      rx_.push_back(
        node_.create_subscription<rover_msgs::msg::CanFrame>(
          codec::for_wheel(pattern, devices_[board]), qos,
          [this, board](rover_msgs::msg::CanFrame::ConstSharedPtr msg) {on_frame(board, *msg);}));
    }
  }

  // More values, or a worse level, for a board's diagnostics status.
  void status(Status more) {more_ = std::move(more);}
  codec::DecodeCounts & counts(std::size_t board = 0) {return diagnostics_.board(board);}
  const std::vector<std::string> & devices() const {return devices_;}

private:
  void on_frame(std::size_t board, const rover_msgs::msg::CanFrame & msg)
  {
    if (!errors_[board].empty()) {
      return;
    }
    try {
      const std::optional<bool> used = handler_(board, msg);
      if (!used) {
        return;
      }
      if (*used) {
        ++counts(board).decoded;
      } else {
        ++counts(board).ignored;
        RCLCPP_WARN_THROTTLE(
          node_.get_logger(), *node_.get_clock(), 1000,
          "%s: frame of type %u ignored, short or out of range", devices_[board].c_str(),
          msg.type);
      }
    } catch (const std::exception & error) {
      errors_[board] = error.what();
      RCLCPP_ERROR(
        node_.get_logger(), "%s: no longer read after an error: %s", devices_[board].c_str(),
        error.what());
    }
  }

  rclcpp::Node & node_;
  std::vector<std::string> devices_;
  codec::DecoderDiagnostics diagnostics_;
  std::vector<std::string> errors_;  // an exception while decoding: this board is no longer read
  Handler handler_;
  Status more_;
  std::vector<rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr> rx_;
};

}  // namespace rover_sensors
