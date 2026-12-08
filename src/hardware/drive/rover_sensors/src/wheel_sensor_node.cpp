// The four wheel boards, what they say: their frames to readings.
// Every frame is published as it arrives: nothing is stored, repeated or thinned.
// Whether a board answers the heartbeat is not judged here, can_manager of rover_can reports that.
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/field_param.hpp"
#include "rover_can/codec/wheels.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/wheel_encoders.hpp"
#include "rover_sensors/motors/limit_switches.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_sensors
{

using namespace rover_can::codec;  // NOLINT
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::WheelEncoders;
using std_msgs::msg::Int8MultiArray;

namespace
{

Int8MultiArray flags(int32_t first, int32_t second)
{
  Int8MultiArray msg;
  msg.data = {static_cast<int8_t>(first != 0), static_cast<int8_t>(second != 0)};
  return msg;
}

}  // namespace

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
    rclcpp::Publisher<WheelEncoders>::SharedPtr encoders;
    rclcpp::Publisher<Int8MultiArray>::SharedPtr health;
    rclcpp::Publisher<Int8MultiArray>::SharedPtr limit;
    LimitSwitches switches;
    rclcpp::Subscription<CanFrame>::SharedPtr frames;
    std::optional<Values> check;  // the last sensor check reply, see check_ for the order
    DecodeCounts counts;
    uint64_t reported = 0;  // ignored frames at the last diagnostics
    std::string error;      // an exception while decoding: this board is no longer read
  };

  double positive(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!(value > 0.0 && value <= 1e6)) {
      throw std::invalid_argument("parameter " + name + " must be above zero");
    }
    return value;
  }

  void declare_layouts()
  {
    motor_ = message_param(
      *this, "motor", 0, 8, {{"steer_quad", 0, "int16"}, {"drive_quad", 2, "int16"},
        {"steer_current", 4, "int16"}, {"drive_current", 6, "int16"}});
    sensor_ = message_param(
      *this, "sensor", 1, 4, {{"steer_mag", 0, "uint16", 0x0FFF}, {"steer_rate", 2, "int16"}});
    check_ = message_param(
      *this, "sensor_check", 3, 4, {{"as5600_status", 0, "uint8", 0x20},
        {"bno_status", 1, "uint8"}, {"bno_ok", 2, "uint8"}, {"i2c_errors", 3, "uint8"}});
    limit_ = message_param(
      *this, "limit", 10, 2, {{"first", 0, "uint8"}, {"second", 1, "uint8"}});
    const std::array<uint8_t, 4> types{motor_.type, sensor_.type, check_.type, limit_.type};
    for (std::size_t i = 0; i < types.size(); ++i) {
      for (std::size_t j = i + 1; j < types.size(); ++j) {
        if (types[i] == types[j]) {
          throw std::invalid_argument(
                  "parameters motor.type, sensor.type, sensor_check.type and limit.type "
                  "must differ");
        }
      }
    }
  }

  void connect()
  {
    const auto topic = [this](const std::string & name, const std::string & fallback) {
        return declare_parameter<std::string>(name, fallback);
      };
    const auto rx_topic = topic("rx_topic", "can/{device}/rx");
    const auto encoder_topic = topic("encoder_topic", "encoder_data_{W}");
    const auto health_topic = topic("sensor_check_topic", "sensor_check_{w}");
    const auto limit_topic = topic("limit_switch_topic", "ls_{w}");
    const auto rx_qos = depth_param(*this, "rx_depth", 1000);
    const auto sensor_qos = depth_param(*this, "sensor_depth", 1000);
    diagnostics_ = create_publisher<DiagnosticArray>(
      topic("diagnostics_topic", "diagnostics"), rclcpp::QoS(10));
    for (std::size_t i = 0; i < kWheels; ++i) {
      Wheel & wheel = wheels_[i];
      wheel.name = kWheelNames[i];
      // not used to read: the driver puts a board's frames on its own topic. Declared so that the
      // file says which board it is, and a test compares it with the driver's table.
      integer_param(*this, "node_id." + wheel.name, static_cast<int64_t>(i) + 1, 0, 255);
      wheel.encoders =
        create_publisher<WheelEncoders>(for_wheel(encoder_topic, wheel.name), sensor_qos);
      wheel.health =
        create_publisher<Int8MultiArray>(for_wheel(health_topic, wheel.name), sensor_qos);
      wheel.switches = limit_switches_param(*this, wheel.name + ".");
      wheel.limit =
        create_publisher<Int8MultiArray>(for_wheel(limit_topic, wheel.name), sensor_qos);
      wheel.frames = create_subscription<CanFrame>(
        for_wheel(rx_topic, wheel.name), rx_qos,
        [this, &wheel](CanFrame::ConstSharedPtr msg) {on_frame(wheel, *msg);});
    }
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / positive("diagnostics_rate", 2.0)),
      [this]() {report();});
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
    const Message * message = nullptr;
    for (const Message * known : {&motor_, &sensor_, &check_, &limit_}) {
      if (frame.type == known->type) {
        message = known;
      }
    }
    if (message == nullptr) {
      return;  // a type we have no use for
    }
    if (frame.length < message->length) {
      ++wheel.counts.ignored;
      return;
    }
    const auto values = read(*message, frame.data, frame.length);
    if (!values) {
      ++wheel.counts.ignored;
      return;
    }
    ++wheel.counts.decoded;
    const Values & v = *values;
    if (message == &check_) {
      wheel.check = v;
      wheel.health->publish(flags(v[0], v[2]));  // [mag_ok, imu_ok]
    } else if (message == &limit_) {
      wheel.limit->publish(wheel.switches.read(v[0], v[1]));
    } else {
      auto out = std::make_unique<WheelEncoders>();
      out->header.stamp = frame.header.stamp;
      if (message == &motor_) {
        out->has_motor = true;
        out->steer_quad = v[0];
        out->drive_quad = v[1];
        out->steer_current = v[2];
        out->drive_current = v[3];
      } else {
        out->has_sensor = true;
        out->steer_mag = v[0];
        out->steer_rate = v[1];
      }
      wheel.encoders->publish(std::move(out));
    }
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
      bool sensor_fault = false;
      if (wheel.check) {
        const Values & c = *wheel.check;
        add_value(status, "magnet_detected", c[0] != 0 ? "true" : "false");
        add_value(status, "bno_status", std::to_string(c[1]));
        add_value(status, "bno_ok", c[2] != 0 ? "true" : "false");
        add_value(status, "i2c_errors", std::to_string(c[3]));
        sensor_fault = c[0] == 0 || c[2] == 0;
      }

      const uint64_t unread = wheel.counts.ignored.load();
      status.level = DiagnosticStatus::WARN;
      if (!wheel.error.empty()) {
        status.level = DiagnosticStatus::ERROR;
        status.message = "disabled: " + wheel.error;
      } else if (sensor_fault) {
        status.message = "steering sensor fault";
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

  Message motor_, sensor_, check_, limit_;
  std::array<Wheel, kWheels> wheels_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_sensors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::WheelSensorNode)
