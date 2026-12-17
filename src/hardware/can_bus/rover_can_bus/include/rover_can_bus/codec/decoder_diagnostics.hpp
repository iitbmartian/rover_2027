// What every decoder node counts and reports in its diagnostics entry, with the same keys:
//   board    name of the board
//   decoded  frames of a type we read, decoded and used
//   ignored  frames of a type we read, dropped because short or unreadable
//   refused  commands not sent because a value was not finite or out of range
// Frames of a type we do not read are not counted.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_can_bus::codec
{

struct DecodeCounts
{
  std::atomic<uint64_t> decoded{0};
  std::atomic<uint64_t> ignored{0};
  std::atomic<uint64_t> refused{0};
};

inline void add_value(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
  const std::string & value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  status.values.push_back(item);
}

inline void add_decode_values(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & board,
  const DecodeCounts & counts)
{
  add_value(status, "board", board);
  add_value(status, "decoded", std::to_string(counts.decoded.load()));
  add_value(status, "ignored", std::to_string(counts.ignored.load()));
  add_value(status, "refused", std::to_string(counts.refused.load()));
}

// The wrist, base and ODrive nodes: one status per board, "<node>: <board>", WARN while ignored or
// refused grew since the last report. Parameters diagnostics_topic and diagnostics_rate (Hz).
class DecoderDiagnostics
{
public:
  DecoderDiagnostics(rclcpp::Node & node, const std::vector<std::string> & boards)
  : node_(node), boards_(boards), counts_(boards.size()), before_(boards.size())
  {
    using diagnostic_msgs::msg::DiagnosticArray;
    const auto topic = node.declare_parameter<std::string>("diagnostics_topic", "diagnostics");
    const double rate = node.declare_parameter<double>("diagnostics_rate", 2.0);
    if (!(rate > 0.0 && rate <= 1000.0)) {
      throw std::invalid_argument("parameter diagnostics_rate must be above 0, at most 1000 Hz");
    }
    publisher_ = node.create_publisher<DiagnosticArray>(topic, rclcpp::QoS(10));
    timer_ = node.create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {report();});
  }

  DecodeCounts & board(std::size_t i) {return counts_[i];}

  // Called for each board's status before it is sent: more values, or a worse level.
  using Extra = std::function<void (std::size_t, diagnostic_msgs::msg::DiagnosticStatus &)>;
  void extra(Extra more) {extra_ = std::move(more);}

private:
  struct Before
  {
    uint64_t ignored = 0;
    uint64_t refused = 0;
  };

  void report()
  {
    using diagnostic_msgs::msg::DiagnosticArray;
    using diagnostic_msgs::msg::DiagnosticStatus;
    DiagnosticArray array;
    array.header.stamp = node_.now();
    for (std::size_t i = 0; i < boards_.size(); ++i) {
      DiagnosticStatus status;
      status.name = std::string(node_.get_name()) + ": " + boards_[i];
      status.hardware_id = boards_[i];
      add_decode_values(status, boards_[i], counts_[i]);
      const uint64_t ignored = counts_[i].ignored.load();
      const uint64_t refused = counts_[i].refused.load();
      if (ignored > before_[i].ignored) {
        status.level = DiagnosticStatus::WARN;
        status.message = "short or unreadable frames";
      } else if (refused > before_[i].refused) {
        status.level = DiagnosticStatus::WARN;
        status.message = "refusing commands";
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      before_[i] = {ignored, refused};
      if (extra_) {
        extra_(i, status);
      }
      array.status.push_back(status);
    }
    publisher_->publish(array);
  }

  Extra extra_;
  rclcpp::Node & node_;
  std::vector<std::string> boards_;
  std::vector<DecodeCounts> counts_;
  std::vector<Before> before_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_can_bus::codec
