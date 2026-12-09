// The four wheel boards, what they say: one WheelBoardState per sensors frame and one
// WheelLimitEvent per limit frame. Every frame is published as it arrives: nothing is stored,
// repeated or thinned. Whether a board answers the heartbeat is not judged here, can_manager of
// rover_can reports that.
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/field_param.hpp"
#include "rover_can/codec/wheels.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/wheel_board_state.hpp"
#include "rover_msgs/msg/wheel_limit_event.hpp"
#include "rover_sensors/wheel/board_state.hpp"
#include "rover_sensors/wheel/wheel_frame_codec.hpp"

namespace rover_sensors
{

using namespace rover_can::codec;  // NOLINT
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::WheelBoardState;
using rover_msgs::msg::WheelLimitEvent;

class WheelSensorNode : public rclcpp::Node
{
public:
  explicit WheelSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wheel_sensor", options)
  {
    declare_layouts();
    connect();
  }

private:
  struct Wheel
  {
    std::string name;
    BoardState board;
    rclcpp::Subscription<CanFrame>::SharedPtr frames;
    DecodeCounts counts;
    uint64_t reported = 0;  // ignored frames at the last diagnostics
    bool heard = false;     // a frame arrived
    std::string error;      // an exception while decoding: this board is no longer read
  };

  // The frame and its fields, with each field's .invalid where it has one.
  WheelFrameCodec codec(
    const std::string & name, int type, int length, const std::vector<FieldDefault> & fields)
  {
    const Message message = message_param(*this, name, type, length, fields);
    std::vector<std::optional<int64_t>> invalid;
    for (const auto & field : fields) {
      constexpr int64_t kNone = INT64_MIN;  // no raw value of a field is this low
      const auto value =
        declare_parameter<int64_t>(name + "." + field.name + ".invalid", kNone);
      invalid.push_back(value == kNone ? std::nullopt : std::optional<int64_t>(value));
    }
    return WheelFrameCodec(message, invalid);
  }

  void declare_layouts()
  {
    // offsets, types, scales and invalid markers: configs/can/classes/wheel.yaml
    sensors_ = codec(
      "sensors", 4, 8, {{"drive_current", 0, "int16"}, {"steer_current", 2, "int16"},
        {"drive_velocity", 4, "int16"}, {"steer_angle", 6, "int16"}});
    reply_ = codec(
      "heartbeat_reply", 6, 8, {{"sum", 0, "uint16"}, {"state", 2, "uint8"},
        {"protocol_version", 3, "uint8"}, {"config_hash", 4, "uint16"},
        {"last_sequence", 6, "uint8"}, {"overflows", 7, "uint8"}});
    limit_ = codec("limit", 10, 2, {{"left", 0, "uint8"}, {"right", 1, "uint8"}});
    if (sensors_.type() == reply_.type() || sensors_.type() == limit_.type() ||
      reply_.type() == limit_.type())
    {
      throw std::invalid_argument(
              "parameters sensors.type, heartbeat_reply.type and limit.type must differ");
    }
  }

  StateBits state_bits()
  {
    const auto bit = [this](const std::string & name, int fallback) {
        return static_cast<int>(integer_param(*this, "state_bits." + name, fallback, 0, 7));
      };
    StateBits bits;
    bits.restarted = bit("restarted", 0);
    bits.limit_left = bit("limit_left", 1);
    bits.limit_right = bit("limit_right", 2);
    bits.steer_cut = bit("steer_cut", 3);
    bits.filter_fault = bit("filter_fault", 4);
    bit("motors_timed_out", 5);
    return bits;
  }

  void connect()
  {
    const auto topic = [this](const std::string & name, const std::string & fallback) {
        return declare_parameter<std::string>(name, fallback);
      };
    const auto rx_topic = topic("rx_topic", "can/{device}/rx");
    const auto rx_qos = depth_param(*this, "rx_depth", 1000);
    const auto sensor_qos = depth_param(*this, "sensor_depth", 1000);
    state_ = create_publisher<WheelBoardState>(
      topic("state_topic", "hw/drive/wheel_state"), sensor_qos);
    events_ = create_publisher<WheelLimitEvent>(
      topic("limit_topic", "hw/drive/limit"), sensor_qos);
    diagnostics_ = create_publisher<DiagnosticArray>(
      topic("diagnostics_topic", "diagnostics"), rclcpp::QoS(10));
    const int version = static_cast<int>(integer_param(*this, "protocol_version", 1, 0, 255));
    const StateBits bits = state_bits();
    for (std::size_t i = 0; i < kWheels; ++i) {
      Wheel & wheel = wheels_[i];
      wheel.name = kWheelNames[i];
      // not used to read: the driver puts a board's frames on its own topic. Declared so that the
      // file says which board it is, and a test compares it with the driver's table.
      integer_param(*this, "node_id." + wheel.name, static_cast<int64_t>(i) + 1, 0, 255);
      const auto hash = integer_param(*this, "config_hash." + wheel.name, -1, -1, 0xFFFF);
      wheel.board = BoardState(bits, version, static_cast<int>(hash));
      wheel.frames = create_subscription<CanFrame>(
        for_wheel(rx_topic, wheel.name), rx_qos,
        [this, &wheel](CanFrame::ConstSharedPtr msg) {on_frame(wheel, *msg);});
    }
    const double rate = declare_parameter<double>("diagnostics_rate", 2.0);
    if (!(rate > 0.0 && rate <= 1e6)) {
      throw std::invalid_argument("parameter diagnostics_rate must be above zero");
    }
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {report();});
  }

  // A fault in one board's frames must not take the others, or the driver, down with it.
  void on_frame(Wheel & wheel, const CanFrame & frame)
  {
    if (!wheel.error.empty()) {
      return;
    }
    try {
      decode_frame(wheel, frame);
    } catch (const std::exception & error) {
      wheel.error = error.what();
      RCLCPP_ERROR(
        get_logger(), "%s: no longer read after an error: %s", wheel.name.c_str(), error.what());
    }
  }

  void decode_frame(Wheel & wheel, const CanFrame & frame)
  {
    const WheelFrameCodec * codec = nullptr;
    for (const WheelFrameCodec * known : {&sensors_, &reply_, &limit_}) {
      if (frame.type == known->type()) {
        codec = known;
      }
    }
    if (codec == nullptr) {
      return;  // a type we have no use for
    }
    const auto values = codec->read(frame.data, frame.length);
    if (!values) {
      ++wheel.counts.ignored;
      return;
    }
    ++wheel.counts.decoded;
    wheel.heard = true;
    const std::vector<double> & v = *values;
    if (codec == &sensors_) {
      publish_state(wheel, frame, v);
    } else if (codec == &reply_) {
      wheel.board.reply(static_cast<int>(v[1]), static_cast<int>(v[2]), static_cast<int>(v[3]));
    } else {
      publish_limit(wheel, frame, v[0] != 0.0, v[1] != 0.0);
    }
  }

  void publish_state(Wheel & wheel, const CanFrame & frame, const std::vector<double> & v)
  {
    auto out = std::make_unique<WheelBoardState>();
    out->header.stamp = frame.header.stamp;
    out->wheel = wheel.name;
    out->drive_current = static_cast<float>(v[0]);
    out->steer_current = static_cast<float>(v[1]);
    out->drive_velocity = v[2];
    out->steer_angle = v[3];
    out->flags = wheel.board.flags();
    state_->publish(std::move(out));
  }

  void publish_limit(Wheel & wheel, const CanFrame & frame, bool left, bool right)
  {
    if ((left && !wheel.board.left()) || (right && !wheel.board.right())) {
      RCLCPP_WARN(
        get_logger(), "%s: steering limit switch %s pressed, the board blocks that direction",
        wheel.name.c_str(), left && right ? "left and right" : left ? "left" : "right");
    }
    wheel.board.limit(left, right);
    auto out = std::make_unique<WheelLimitEvent>();
    out->header.stamp = frame.header.stamp;
    out->wheel = wheel.name;
    out->left = left;
    out->right = right;
    events_->publish(std::move(out));
  }

  void report()
  {
    DiagnosticArray array;
    array.header.stamp = now();
    for (Wheel & wheel : wheels_) {
      DiagnosticStatus status;
      status.name = std::string(get_name()) + ": " + wheel.name;
      status.hardware_id = wheel.name;
      add_decode_values(status, wheel.name, wheel.counts);
      const auto flags = wheel.board.flags();
      add_value(status, "ready", flags & BoardState::kReady ? "true" : "false");
      const uint64_t unread = wheel.counts.ignored.load();
      status.level = DiagnosticStatus::WARN;
      if (!wheel.error.empty()) {
        status.level = DiagnosticStatus::ERROR;
        status.message = "disabled: " + wheel.error;
      } else if (wheel.heard && !wheel.board.not_ready().empty()) {
        status.message = "not ready: " + wheel.board.not_ready();
      } else if (flags & BoardState::kFilterFault) {
        status.message = "steering angle filter fault";
      } else if (flags & (BoardState::kLimitLeft | BoardState::kLimitRight)) {
        status.message = "steering limit switch pressed";
      } else if (unread > wheel.reported) {
        status.message = "short or unreadable frames";
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      wheel.reported = unread;
      array.status.push_back(status);
    }
    diagnostics_->publish(array);
  }

  WheelFrameCodec sensors_, reply_, limit_;
  std::array<Wheel, kWheels> wheels_;
  rclcpp::Publisher<WheelBoardState>::SharedPtr state_;
  rclcpp::Publisher<WheelLimitEvent>::SharedPtr events_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::WheelSensorNode)
