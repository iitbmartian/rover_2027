// The four wheel boards, what they are sent: drive_command to their frames, heartbeat numbers and
// the steering sensor check, which a board only answers when asked. Nothing is read from the bus:
// rover_sensors reads the boards and can_manager of rover_can judges their heartbeat replies.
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
#include "rover_actuators/wheel_logic.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/field_param.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "rover_msgs/msg/drive_command.hpp"

namespace rover_actuators
{

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::BoardHealth;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::CanHealth;
using rover_msgs::msg::DriveCommand;

namespace
{

constexpr int kWarnPeriodMs = 1000;

}  // namespace

class WheelActuatorNode : public rclcpp::Node
{
public:
  explicit WheelActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wheel_actuator", options), random_(std::random_device{}())
  {
    declare_layouts();
    declare_heartbeat();
    declare_sensor_check();
    // pwm_max has one home, drive_actuator.pwm_max in rover_actuators's real_drive.yaml: the adapter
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
    rclcpp::Publisher<CanFrame>::SharedPtr tx;  // this board's can/<board>/tx
    bool silent = false;      // can_manager's newest report: the board is not answering
    uint64_t unanswered = 0;  // commands sent while it was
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
    drive_ = message_param(*this, "drive_pwm", 8, 2, {{"direction", 0, "uint8"}, {"pwm", 1, "uint8"}});
    steer_ = message_param(*this, "steer_pwm", 7, 2, {{"direction", 0, "uint8"}, {"pwm", 1, "uint8"}});
    beat_ = message_param(*this, "heartbeat", 2, 2, {{"first", 0, "uint8"}, {"second", 1, "uint8"}});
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
    value_max_ = static_cast<int>(integer_param(*this, "heartbeat.value_max", 252, 0, 1 << 20));
    const double top = value_max_ + kWheels - 1.0;
    if (!write(beat_, {top, top})) {
      throw std::invalid_argument("parameter heartbeat.value_max does not fit in the heartbeat");
    }
  }

  void connect()
  {
    const auto topic = [this](const std::string & name, const std::string & fallback) {
        return declare_parameter<std::string>(name, fallback);
      };
    const auto tx_topic = topic("tx_topic", "can/{device}/tx");
    const auto tx_qos = depth_param(*this, "tx_depth", 100);
    diagnostics_ = create_publisher<DiagnosticArray>(
      topic("diagnostics_topic", "diagnostics"), rclcpp::QoS(10));
    for (std::size_t i = 0; i < kWheels; ++i) {
      Wheel & wheel = wheels_[i];
      wheel.name = kWheelNames[i];
      wheel.node_id = static_cast<uint8_t>(
        integer_param(*this, "node_id." + wheel.name, static_cast<int64_t>(i) + 1, 0, 255));
      wheel.tx = create_publisher<CanFrame>(for_wheel(tx_topic, wheel.name), tx_qos);
    }
    command_ = create_subscription<DriveCommand>(
      topic("command_topic", "drive_command"), depth_param(*this, "command_depth", 1),
      [this](DriveCommand::ConstSharedPtr msg) {on_command(*msg);});
    command_timeout_ = positive("command_timeout", 0.5);
    health_timeout_ = positive("health_timeout", 2.0);
    // can_manager's report is latched; a latched topic cannot go through intra process comms
    rclcpp::SubscriptionOptions latched;
    latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    health_ = create_subscription<CanHealth>(
      topic("health_topic", "can/health"), rclcpp::QoS(1).reliable().transient_local(),
      [this](CanHealth::ConstSharedPtr msg) {on_health(*msg);}, latched);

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

  void on_health(const CanHealth & msg)
  {
    health_time_ = steady_seconds();
    for (Wheel & wheel : wheels_) {
      wheel.silent = false;
      for (const auto & board : msg.boards) {
        if (board.name == wheel.name) {
          wheel.silent = board.state == BoardHealth::UNHEALTHY ||
            board.state == BoardHealth::LOST || board.state == BoardHealth::STOPPED;
        }
      }
    }
  }

  void on_command(const DriveCommand & msg)
  {
    command_time_ = steady_seconds();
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
    const bool heard = steady_seconds() - health_time_ < health_timeout_;
    for (std::size_t i = 0; i < kWheels; ++i) {
      if (heard && wheels_[i].silent) {
        ++wheels_[i].unanswered;  // still sent, but to a board known not to answer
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
      send(
        wheels_[i], beat_,
        {static_cast<double>(a + offset), static_cast<double>(b + offset)});
    }
  }

  void report()
  {
    DiagnosticArray array;
    array.header.stamp = now();
    // only after a first command: a stack that nothing drives yet is quiet
    const bool lost = command_time_ && steady_seconds() - *command_time_ > command_timeout_;
    for (Wheel & wheel : wheels_) {
      DiagnosticStatus status;
      status.name = std::string(get_name()) + ": " + wheel.name;
      status.hardware_id = wheel.name;
      DecodeCounts counts;
      counts.refused = refused_ + wheel.unanswered;  // refused ones are for every board
      add_decode_values(status, wheel.name, counts);
      if (lost) {
        status.level = DiagnosticStatus::WARN;
        status.message = "drive_command silent";
      } else if (refused_ > reported_refused_) {
        status.level = DiagnosticStatus::WARN;
        status.message = "refusing drive commands";
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      array.status.push_back(status);
    }
    reported_refused_ = refused_;
    diagnostics_->publish(array);
  }

  Message drive_, steer_, beat_, ask_;
  double check_period_ = 0.0;
  std::array<Wheel, kWheels> wheels_;
  static constexpr int32_t kPwmField = 255;  // the largest value of the 8 bit pwm field
  double period_ = 0.0;
  int value_max_ = 0;
  std::mt19937 random_;
  uint64_t refused_ = 0;
  uint64_t reported_refused_ = 0;
  double command_timeout_ = 0.0;
  std::optional<double> command_time_;  // of the newest drive_command
  double health_timeout_ = 0.0;
  double health_time_ = -1e18;  // of the newest can/health
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<DriveCommand>::SharedPtr command_;
  rclcpp::Subscription<CanHealth>::SharedPtr health_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr check_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::WheelActuatorNode)
