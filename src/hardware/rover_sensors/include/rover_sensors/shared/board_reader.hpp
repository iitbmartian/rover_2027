// The reading side of one board: its rx topic, the counts of its frames and its diagnostics entry.
// Whether the board answers the heartbeat is not judged here, can_manager of rover_can reports that.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_sensors
{

namespace codec = rover_can::codec;

// Example: in a sensor node whose parameter device is wrist, with one reading type 2:
//   BoardReader board_(*this);                     // can/wrist/rx, diagnostics entry
//   board_.start({2}, [this](const CanFrame & frame) -> std::optional<bool> {
//     return frame.type == 2 ? std::optional<bool>(publish(frame)) : std::nullopt;
//   });
class BoardReader
{
public:
  // A frame of the board: nullopt for a type the node does not read, else whether it could be used.
  using Handler = std::function<std::optional<bool>(const rover_msgs::msg::CanFrame &)>;
  using Status = std::function<void (diagnostic_msgs::msg::DiagnosticStatus &)>;

  // Declares device, diagnostics_topic and diagnostics_rate.
  explicit BoardReader(rclcpp::Node & node)
  : node_(node), device_(codec::device_param(node)),
    diagnostics_(node, std::vector<std::string>{device_})
  {
    diagnostics_.extra(
      [this](std::size_t, diagnostic_msgs::msg::DiagnosticStatus & status) {
        if (more_) {
          more_(status);
        }
      });
  }

  // Declares rx_topic and rx_depth and reads the board's frames. read_types: what the handler reads,
  // all different.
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
    rx_ = node_.create_subscription<rover_msgs::msg::CanFrame>(
      codec::device_topic(
        node_.declare_parameter<std::string>("rx_topic", "can/{device}/rx"), device_),
      codec::depth_param(node_, "rx_depth", 1000),
      [this](rover_msgs::msg::CanFrame::ConstSharedPtr msg) {on_frame(*msg);});
  }

  // More values, or a worse level, for the board's diagnostics status.
  void status(Status more) {more_ = std::move(more);}
  codec::DecodeCounts & counts() {return diagnostics_.board(0);}
  const std::string & device() const {return device_;}

private:
  void on_frame(const rover_msgs::msg::CanFrame & msg)
  {
    const std::optional<bool> used = handler_(msg);
    if (!used) {
      return;
    }
    if (*used) {
      ++counts().decoded;
    } else {
      ++counts().ignored;
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000,
        "frame of type %u ignored, short or out of range", msg.type);
    }
  }

  rclcpp::Node & node_;
  std::string device_;
  codec::DecoderDiagnostics diagnostics_;
  Handler handler_;
  Status more_;
  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr rx_;
};

}  // namespace rover_sensors
