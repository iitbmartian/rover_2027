// The four wheel boards (class wheel of the STM32 Blackpill boards), what they are sent: hw/drive/duty to one motors frame per board, and the
// heartbeat. Nothing is read from the bus: rover_sensors reads the boards and can_manager of
// rover_can judges their heartbeat replies.
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_actuators/stm32_blackpill/wheel/heartbeat_source.hpp"
#include "rover_actuators/stm32_blackpill/wheel/motor_frame_codec.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/field_param.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rover_actuators
{

using namespace rover_can::codec;  // NOLINT
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::BoardHealth;
using rover_msgs::msg::CanFrame;
using rover_msgs::msg::CanHealth;
using sensor_msgs::msg::JointState;

class WheelActuatorNode : public rclcpp::Node
{
public:
  explicit WheelActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wheel_actuator", options)
  {
    declare_layouts();
    connect();
  }

private:
  static constexpr int kWarnPeriodMs = 1000;

  struct Wheel
  {
    std::string name;
    uint8_t node_id = 0;
    uint8_t sequence = 0;     // of the last motors frame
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
    // types, lengths, offsets and scales of both frames: configs/can/classes/wheel.yaml
    codec_ = MotorFrameCodec(required_.message("motors", {"drive", "steer", "sequence"}));
    beat_ = required_.message("heartbeat", {"first", "second"});
    period_ = required_.seconds("heartbeat.period");
    const int value_max = static_cast<int>(required_.integer("heartbeat.value_max", 0, 1 << 20));
    const double top = value_max + kWheels - 1.0;
    if (!write(beat_, {top, top})) {
      throw std::invalid_argument("parameter heartbeat.value_max does not fit in the heartbeat");
    }
    source_ = std::make_unique<HeartbeatSource>(value_max, std::random_device{}());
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
      wheel.node_id = static_cast<uint8_t>(required_.integer("node_id." + wheel.name, 0, 255));
      wheel.tx = create_publisher<CanFrame>(for_wheel(tx_topic, wheel.name), tx_qos);
    }
    command_ = create_subscription<JointState>(
      topic("duty_topic", "hw/drive/duty"), depth_param(*this, "command_depth", 1),
      [this](JointState::ConstSharedPtr msg) {on_duty(*msg);});
    command_timeout_ = positive("command_timeout", 0.5);
    health_timeout_ = positive("health_timeout", 2.0);
    // can_manager's report is latched; a latched topic cannot go through intra process comms
    rclcpp::SubscriptionOptions latched;
    latched.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto health_topics = declare_parameter<std::vector<std::string>>(
      "health_topics", {"can/health", "can/can1/health"});  // one can_manager for each bus
    for (const auto & health_topic : health_topics) {
      health_.push_back(
        create_subscription<CanHealth>(
          health_topic, rclcpp::QoS(1).reliable().transient_local(),
          [this](CanHealth::ConstSharedPtr msg) {on_health(*msg);}, latched));
    }
    heartbeat_timer_ = create_wall_timer(
      std::chrono::duration<double>(period_), [this]() {beat();});
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / positive("diagnostics_rate", 2.0)),
      [this]() {report();});
  }

  void publish(Wheel & wheel, const Message & message, const std::optional<Data> & data)
  {
    if (!data) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs, "node %u type %u: value does not fit",
        wheel.node_id, message.type);
      return;
    }
    auto frame = std::make_unique<CanFrame>();
    frame->header.stamp = now();
    frame->node_id = wheel.node_id;
    frame->type = message.type;
    frame->length = message.length;
    frame->data = *data;
    wheel.tx->publish(std::move(frame));
  }

  void on_health(const CanHealth & msg)
  {
    health_time_ = steady_seconds();
    for (Wheel & wheel : wheels_) {
      for (const auto & board : msg.boards) {  // a report lists the boards of its bus only
        if (board.name == wheel.name) {
          wheel.silent = board.state == BoardHealth::UNHEALTHY ||
            board.state == BoardHealth::LOST || board.state == BoardHealth::STOPPED;
        }
      }
    }
  }

  void on_duty(const JointState & msg)
  {
    command_time_ = steady_seconds();
    Duties duties;
    const std::string why = codec_.read(msg.name, msg.effort, duties);
    if (!why.empty()) {
      // The whole four wheel command is refused, not only the wheel that is wrong: sending three
      // wheels and dropping one would drive the rover sideways. Nothing is sent and the driver
      // stops the motors if no good command follows. The reason is logged and counted.
      ++refused_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnPeriodMs, "duty command refused: %s", why.c_str());
      return;
    }
    const bool heard = steady_seconds() - health_time_ < health_timeout_;
    for (std::size_t i = 0; i < kWheels; ++i) {
      Wheel & wheel = wheels_[i];
      if (heard && wheel.silent) {
        ++wheel.unanswered;  // still sent, but to a board known not to answer
      }
      publish(wheel, codec_.message(), codec_.frame(duties[i], wheel.sequence));
    }
  }

  void beat()
  {
    source_->next();
    for (std::size_t i = 0; i < kWheels; ++i) {
      const auto [first, second] = source_->of(i);
      publish(wheels_[i], beat_, write(beat_, {first, second}));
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
        status.message = "duty command silent";
      } else if (refused_ > reported_refused_) {
        status.level = DiagnosticStatus::WARN;
        status.message = "refusing duty commands";
      } else {
        status.level = DiagnosticStatus::OK;
        status.message = "ok";
      }
      array.status.push_back(status);
    }
    reported_refused_ = refused_;
    diagnostics_->publish(array);
  }

  const RequiredParams required_{*this, "wheel"};
  MotorFrameCodec codec_;
  Message beat_;
  std::unique_ptr<HeartbeatSource> source_;
  std::array<Wheel, kWheels> wheels_;
  double period_ = 0.0;
  uint64_t refused_ = 0;
  uint64_t reported_refused_ = 0;
  double command_timeout_ = 0.0;
  std::optional<double> command_time_;  // of the newest duty command
  double health_timeout_ = 0.0;
  double health_time_ = -1e18;  // of the newest can/health
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<JointState>::SharedPtr command_;
  std::vector<rclcpp::Subscription<CanHealth>::SharedPtr> health_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::WheelActuatorNode)
