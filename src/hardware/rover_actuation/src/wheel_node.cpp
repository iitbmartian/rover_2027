// The four wheel boards: their frames to readings, drive_command to their frames, a heartbeat, and
// the steering sensor check, which a board only answers when asked.
// Every frame is published as it arrives: nothing is stored, repeated or thinned.
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuation/decoder_diagnostics.hpp"
#include "rover_actuation/field_param.hpp"
#include "rover_actuation/wheel_logic.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/drive_command.hpp"
#include "rover_msgs/msg/wheel_encoders.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_actuation
{

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::DriveCommand;
using rover_msgs::msg::WheelEncoders;
using std_msgs::msg::Int8MultiArray;

namespace
{

constexpr int kWarnPeriodMs = 1000;

double steady_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// "{w}" and "{device}" are the wheel in lower case, "{W}" in upper case.
std::string for_wheel(std::string topic, const std::string & wheel)
{
  std::string upper = wheel;
  for (char & c : upper) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  for (const auto & [key, text] :
    {std::pair<std::string, std::string>{"{w}", wheel}, {"{W}", upper}, {"{device}", wheel}})
  {
    const auto at = topic.find(key);
    if (at != std::string::npos) {
      topic.replace(at, key.size(), text);
    }
  }
  return topic;
}

Int8MultiArray flags(int32_t first, int32_t second)
{
  Int8MultiArray msg;
  msg.data = {static_cast<int8_t>(first != 0), static_cast<int8_t>(second != 0)};
  return msg;
}

}  // namespace

class WheelNode : public rclcpp::Node
{
public:
  explicit WheelNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wheel", options), random_(std::random_device{}())
  {
    declare_layouts();
    declare_heartbeat();
    declare_sensor_check();
    // pwm_max has one home, can_adapter.pwm_max in rover_actuation's real_drive.yaml: the adapter
    // scales duty to it. Here only what the pwm byte holds is checked, so the two cannot disagree.
    for (const auto * message : {&drive_, &steer_}) {
      if (!write(*message, {1.0, static_cast<double>(kPwmField)})) {
        throw std::invalid_argument("the pwm field of drive_pwm or steer_pwm is not 8 bit");
      }
    }
    connect();
  }

private:
  struct Wheel
  {
    std::string name;
    uint8_t node_id = 0;
    rclcpp::Publisher<WheelEncoders>::SharedPtr encoders;
    rclcpp::Publisher<Int8MultiArray>::SharedPtr health;
    rclcpp::Publisher<Int8MultiArray>::SharedPtr limit;
    rclcpp::Publisher<CanFrame>::SharedPtr tx;  // this board's can/<board>/tx
    rclcpp::Subscription<CanFrame>::SharedPtr frames;
    Heartbeat heartbeat;
    std::optional<Values> check;  // the last sensor check reply, see check_ for the order
    DecodeCounts counts;    // refused is the node's, see refused_
    uint64_t unanswered = 0;  // commands sent while the board's heartbeat was silent or wrong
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
    reply_ = message_param(*this, "heartbeat_reply", 6, 2, {{"sum", 0, "uint16"}});
    drive_ = message_param(*this, "drive_pwm", 8, 2, {{"direction", 0, "uint8"}, {"pwm", 1, "uint8"}});
    steer_ = message_param(*this, "steer_pwm", 7, 2, {{"direction", 0, "uint8"}, {"pwm", 1, "uint8"}});
    beat_ = message_param(*this, "heartbeat", 2, 2, {{"first", 0, "uint8"}, {"second", 1, "uint8"}});
    const std::array<uint8_t, 5> types{
      motor_.type, sensor_.type, check_.type, limit_.type, reply_.type};
    for (std::size_t i = 0; i < types.size(); ++i) {
      for (std::size_t j = i + 1; j < types.size(); ++j) {
        if (types[i] == types[j]) {
          throw std::invalid_argument(
                  "parameters motor.type, sensor.type, sensor_check.type, limit.type and "
                  "heartbeat_reply.type must differ");
        }
      }
    }
  }

  void declare_sensor_check()
  {
    ask_.type = static_cast<uint8_t>(
      integer_param(*this, "sensor_check_request.type", 3, 0, 255));
    ask_.length = static_cast<uint8_t>(
      integer_param(*this, "sensor_check_request.length", 0, 0, 8));
    check_period_ = declare_parameter<double>("sensor_check_request.period", 1.0);
    if (!(check_period_ >= 0.0 && check_period_ <= 1e6)) {
      throw std::invalid_argument("parameter sensor_check_request.period must be 0 (off) or above");
    }
  }

  void declare_heartbeat()
  {
    period_ = positive("heartbeat.period", 0.1);
    timeout_ = positive("heartbeat.timeout", 0.5);
    value_max_ = static_cast<int>(integer_param(*this, "heartbeat.value_max", 252, 0, 1 << 20));
    const double top = value_max_ + kWheels - 1.0;
    if (!write(beat_, {top, top})) {
      throw std::invalid_argument("parameter heartbeat.value_max does not fit in the heartbeat");
    }
  }

  rclcpp::QoS depth(const std::string & name, int fallback)
  {
    return rclcpp::QoS(rclcpp::KeepLast(integer_param(*this, name, fallback, 1, 100000))).reliable();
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
    const auto rx_qos = depth("rx_depth", 1000);
    const auto sensor_qos = depth("sensor_depth", 1000);

    const auto tx_topic = topic("tx_topic", "can/{device}/tx");
    const auto tx_qos = depth("tx_depth", 100);
    diagnostics_ = create_publisher<DiagnosticArray>(
      topic("diagnostics_topic", "diagnostics"), rclcpp::QoS(10));
    for (std::size_t i = 0; i < kWheels; ++i) {
      Wheel & wheel = wheels_[i];
      wheel.name = kWheelNames[i];
      wheel.node_id = static_cast<uint8_t>(
        integer_param(*this, "node_id." + wheel.name, static_cast<int64_t>(i) + 1, 0, 255));
      wheel.encoders =
        create_publisher<WheelEncoders>(for_wheel(encoder_topic, wheel.name), sensor_qos);
      wheel.health =
        create_publisher<Int8MultiArray>(for_wheel(health_topic, wheel.name), sensor_qos);
      wheel.limit =
        create_publisher<Int8MultiArray>(for_wheel(limit_topic, wheel.name), sensor_qos);
      wheel.tx = create_publisher<CanFrame>(for_wheel(tx_topic, wheel.name), tx_qos);
      wheel.heartbeat.start(steady_now(), timeout_);
      wheel.frames = create_subscription<CanFrame>(
        for_wheel(rx_topic, wheel.name), rx_qos,
        [this, &wheel](CanFrame::ConstSharedPtr msg) {on_frame(wheel, *msg);});
    }
    command_ = create_subscription<DriveCommand>(
      topic("command_topic", "drive_command"), depth("command_depth", 1),
      [this](DriveCommand::ConstSharedPtr msg) {on_command(*msg);});

    heartbeat_timer_ = create_wall_timer(
      std::chrono::duration<double>(period_), [this]() {beat();});
    if (check_period_ > 0.0) {
      check_timer_ = create_wall_timer(
        std::chrono::duration<double>(check_period_), [this]() {
          for (Wheel & wheel : wheels_) {
            publish(wheel, ask_, Data{});
          }
        });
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
    for (const Message * known : {&motor_, &sensor_, &check_, &limit_, &reply_}) {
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
    if (message == &reply_) {
      wheel.heartbeat.reply(v[0], steady_now());
    } else if (message == &check_) {
      wheel.check = v;
      wheel.health->publish(flags(v[0], v[2]));  // [mag_ok, imu_ok]
    } else if (message == &limit_) {
      wheel.limit->publish(flags(v[0], v[1]));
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

  void send(Wheel & wheel, const Message & message, const std::vector<double> & values)
  {
    const auto data = write(message, values);
    if (!data) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs, "node %u type %u: value does not fit",
        wheel.node_id, message.type);
      return;
    }
    publish(wheel, message, *data);
  }

  void publish(Wheel & wheel, const Message & message, const Data & data)
  {
    auto frame = std::make_unique<CanFrame>();
    frame->header.stamp = now();
    frame->node_id = wheel.node_id;
    frame->type = message.type;
    frame->length = message.length;
    frame->data = data;
    wheel.tx->publish(std::move(frame));
  }

  void on_command(const DriveCommand & msg)
  {
    std::string why = refusal("drive", msg.drive_direction.size(), msg.drive_pwm, kPwmField);
    if (why.empty()) {
      why = refusal("steer", msg.explicit_direction.size(), msg.explicit_pwm, kPwmField);
    }
    if (!why.empty()) {
      // The whole four wheel command is refused, not only the wheel that is out of range: sending
      // three wheels and dropping one would drive the rover sideways. Nothing is sent and the
      // driver stops the motors if no good command follows. The reason is logged and counted.
      ++refused_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs, "drive command refused: %s", why.c_str());
      return;
    }
    const double time = steady_now();
    for (std::size_t i = 0; i < kWheels; ++i) {
      if (wheels_[i].heartbeat.state(time) != Heartbeat::State::kOk) {
        ++wheels_[i].unanswered;  // still sent, but not to a board known to be alive
      }
      send(
        wheels_[i], drive_,
        {msg.drive_direction[i] ? 1.0 : 0.0, static_cast<double>(msg.drive_pwm[i])});
      send(
        wheels_[i], steer_,
        {msg.explicit_direction[i] ? 1.0 : 0.0, static_cast<double>(msg.explicit_pwm[i])});
    }
  }

  void beat()
  {
    std::uniform_int_distribution<int> any(0, value_max_);
    const int a = any(random_);
    const int b = any(random_);
    for (std::size_t i = 0; i < kWheels; ++i) {
      const int offset = static_cast<int>(i);  // each board gets its own numbers
      wheels_[i].heartbeat.sent(reply_sum(a + b + 2 * offset, reply_.fields[0]));
      send(
        wheels_[i], beat_,
        {static_cast<double>(a + offset), static_cast<double>(b + offset)});
    }
  }

  void report()
  {
    DiagnosticArray array;
    array.header.stamp = now();
    const double time = steady_now();
    for (Wheel & wheel : wheels_) {
      DiagnosticStatus status;
      status.name = std::string(get_name()) + ": " + wheel.name;
      status.hardware_id = wheel.name;
      wheel.counts.refused = refused_ + wheel.unanswered;  // refused ones are for every board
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

      const auto state = wheel.heartbeat.state(time);
      const uint64_t unread = wheel.counts.ignored.load();
      status.level = DiagnosticStatus::WARN;
      if (!wheel.error.empty()) {
        status.level = DiagnosticStatus::ERROR;
        status.message = "disabled: " + wheel.error;
      } else if (state == Heartbeat::State::kSilent) {
        status.level = DiagnosticStatus::ERROR;  // commands to this board are not known to arrive
        status.message = "silent: no heartbeat reply";
      } else if (state == Heartbeat::State::kWrong) {
        status.level = DiagnosticStatus::ERROR;
        status.message = "wrong heartbeat reply";
      } else if (sensor_fault) {
        status.message = "steering sensor fault";
      } else if (unread > wheel.reported) {
        status.message = "short or unreadable frames";
      } else if (refused_ > reported_refused_) {
        status.message = "refusing drive commands";
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      wheel.reported = unread;
      array.status.push_back(status);
    }
    reported_refused_ = refused_;
    diagnostics_->publish(array);
  }

  Message motor_, sensor_, check_, limit_, reply_, drive_, steer_, beat_, ask_;
  double check_period_ = 0.0;
  std::array<Wheel, kWheels> wheels_;
  static constexpr int32_t kPwmField = 255;  // the largest value of the 8 bit pwm field
  double period_ = 0.0;
  double timeout_ = 0.0;
  int value_max_ = 0;
  std::mt19937 random_;
  uint64_t refused_ = 0;
  uint64_t reported_refused_ = 0;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<DriveCommand>::SharedPtr command_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr check_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_actuation

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuation::WheelNode)
