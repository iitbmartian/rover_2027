// The command mux of one board, programs stm32_command_mux, stm32_servo_command_mux and
// odrive_command_mux: plugins rover_can_boards::Stm32CommandMux, Stm32ServoCommandMux and
// OdriveCommandMux. It forwards
// controls_topic or bench_topic to command_topic as CommandMux picks, sends the stop of the board
// (StopCommand) there instead while safety_brake_topic is engaged, and publishes who drives the
// board on source_topic.
//
// Every value is a ROS parameter from rover_configs (configs/can/mux.yaml and boards.yaml) and can
// change while the node runs; MuxParameterTable says which act at once. A change of any other one
// sends the stop, rebuilds the publishers and subscriptions, and then answers every command with
// the stop until a zero command arrives, so a parameter never moves a board by itself.
#include <cstddef>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_can_boards/mux/command_mux.hpp"
#include "rover_can_boards/mux/mux_parameter_table.hpp"
#include "rover_can_boards/mux/mux_parameters.hpp"
#include "rover_can_boards/mux/stop_command.hpp"
#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"
#include "rover_can_boards/stm32/stm32_servo_fields.hpp"
#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"
#include "rover_can_bus/topics/state_subscription.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace rover_can_boards
{

// One mux node per board. `Fields` is the table of the board's message pair, as in BoardNode.
template<typename Fields>
class CommandMuxNode : public rclcpp::Node
{
public:
  using Command = typename Fields::Command;

  explicit CommandMuxNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("command_mux", options),  // the launch gives the real name
    mux_(0.0)
  {
    const MuxParameters parameters(*this);
    auto entries = MuxParameterTable::build(parameters.names());
    rover_can_bus::ParameterChecks::check_set(*get_node_parameters_interface(), entries);
    use(parameters.settings());
    live_ = std::make_unique<rover_can_bus::LiveParameters>(
      get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
      std::move(entries), settings_.restart_delay,
      [this](const std::string & name, const rclcpp::ParameterValue & value) {
        apply_live(name, value.get<double>());
      },
      [this]() {restart();});
  }

private:
  // Takes the settings and builds every publisher, subscription and timer from them.
  void use(const MuxSettings & settings)
  {
    settings_ = settings;
    mux_.set_hold(settings_.bench_hold);
    const auto commands = rclcpp::QoS(
      rclcpp::KeepLast(static_cast<std::size_t>(settings_.command_depth))).reliable();
    command_ = create_publisher<Command>(settings_.command_topic, commands);
    source_ = create_publisher<std_msgs::msg::String>(
      settings_.source_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    controls_ = create_subscription<Command>(
      settings_.controls_topic, commands,
      [this](typename Command::ConstSharedPtr command) {
        answer(mux_.on_controls(rover_can_bus::steady_now(), Fields::is_zero(*command)), *command);
      });
    bench_ = create_subscription<Command>(
      settings_.bench_topic, commands,
      [this](typename Command::ConstSharedPtr command) {
        answer(mux_.on_bench(rover_can_bus::steady_now(), Fields::is_zero(*command)), *command);
      });
    brake_ = std::make_unique<rover_can_bus::StateSubscription<std_msgs::msg::Bool>>(
      *this, settings_.safety_brake_topic,
      [this](const std_msgs::msg::Bool & brake) {on_brake(brake.data);});
    start_checks();
    sent_source_.clear();
    publish_source();
  }

  void start_checks()
  {
    check_ = create_wall_timer(
      rover_can_bus::period(settings_.check_period), [this]() {publish_source();});
  }

  void answer(MuxAnswer found, const Command & command)
  {
    // an axis may always go to rest on its mechanical brake, also while the brake is engaged
    const bool rest = found == MuxAnswer::kStop && Fields::is_rest(command);
    if (found == MuxAnswer::kForward || rest) {
      command_->publish(command);
      stop_.sent(command);
    } else if (found == MuxAnswer::kStop) {
      send_stop();
    }
    publish_source();
  }

  // The stop goes out at once when the brake engages, and for every command while it stays engaged.
  // A release sends nothing: the next command moves the board again.
  void on_brake(bool engaged)
  {
    if (mux_.on_brake(engaged)) {
      send_stop();
    }
    publish_source();
  }

  void send_stop()
  {
    if (auto stop = stop_.due()) {
      stop->header.stamp = now();
      command_->publish(*stop);
    }
  }

  // Publish who drives the board when it changed.
  void publish_source()
  {
    const std::string source = source_name(mux_.source(rover_can_bus::steady_now()));
    if (source != sent_source_) {
      std_msgs::msg::String message;
      message.data = source;
      source_->publish(message);
      sent_source_ = source;
    }
  }

  void apply_live(const std::string & name, double value)
  {
    if (name == "bench_hold") {
      settings_.bench_hold = value;
      mux_.set_hold(value);
    } else if (name == "check_period") {
      settings_.check_period = value;
      start_checks();
    } else if (name == "restart_delay") {
      settings_.restart_delay = value;
      live_->set_restart_delay(value);
    }
    RCLCPP_INFO(get_logger(), "parameter %s is now %g", name.c_str(), value);
  }

  void restart()
  {
    RCLCPP_INFO(get_logger(), "restart: parameters changed, sending the stop and rebuilding");
    send_stop();
    mux_.wait_for_zero();
    try {
      const MuxParameters fresh(*this);
      auto entries = MuxParameterTable::build(fresh.names());
      use(fresh.settings());
      live_->set_entries(std::move(entries));
      live_->set_restart_delay(settings_.restart_delay);
      RCLCPP_INFO(get_logger(), "restart: rebuilt, commands wait for a zero command");
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        get_logger(), "restart failed, the old parts keep running, commands wait for a zero: %s",
        error.what());
    }
  }

  MuxSettings settings_;
  CommandMux mux_;
  StopCommand<Command> stop_;
  std::string sent_source_;
  std::unique_ptr<rover_can_bus::LiveParameters> live_;
  typename rclcpp::Publisher<Command>::SharedPtr command_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_;
  typename rclcpp::Subscription<Command>::SharedPtr controls_;
  typename rclcpp::Subscription<Command>::SharedPtr bench_;
  std::unique_ptr<rover_can_bus::StateSubscription<std_msgs::msg::Bool>> brake_;
  rclcpp::TimerBase::SharedPtr check_;
};

// The mux of a board that speaks Stm32BoardCommand.
class Stm32CommandMux : public CommandMuxNode<Stm32Fields>
{
public:
  explicit Stm32CommandMux(const rclcpp::NodeOptions & options)
  : CommandMuxNode<Stm32Fields>(options) {}
};

// The mux of a board with a servo, Stm32ServoBoardCommand.
class Stm32ServoCommandMux : public CommandMuxNode<Stm32ServoFields>
{
public:
  explicit Stm32ServoCommandMux(const rclcpp::NodeOptions & options)
  : CommandMuxNode<Stm32ServoFields>(options) {}
};

// The mux of an ODrive axis, OdriveBoardCommand.
class OdriveCommandMux : public CommandMuxNode<OdriveFields>
{
public:
  explicit OdriveCommandMux(const rclcpp::NodeOptions & options)
  : CommandMuxNode<OdriveFields>(options) {}
};

}  // namespace rover_can_boards

RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::Stm32CommandMux)
RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::Stm32ServoCommandMux)
RCLCPP_COMPONENTS_REGISTER_NODE(rover_can_boards::OdriveCommandMux)
