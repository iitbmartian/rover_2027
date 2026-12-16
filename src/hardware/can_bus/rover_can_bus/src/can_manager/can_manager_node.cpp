// can_manager: listens to the CAN bus beside the driver, in its own process, and reports the health
// and traffic of the boards. It never sends a frame. Start, stop and restart go to the driver.
//
// Parameters change while the node runs. The live ones (ManagerParameterTable) take effect at
// once. A change of any other one rebuilds the listener, monitor, controller, log, publishers and
// timers in place after restart_delay.
//
// This file only wires the parts together: ManagerParameters (parameters), LiveParameters
// (changes), BusListener (the socket), BusMonitor (the judgement), DriverReport (what the driver
// says), Controller with RosDriverLinks and ControlService (commands), HealthMessage and
// HealthLog (what goes out).
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_manager/control/control_service.hpp"
#include "rover_can_bus/can_manager/control/controller.hpp"
#include "rover_can_bus/can_manager/control/ros_driver_links.hpp"
#include "rover_can_bus/can_manager/health/bus_monitor.hpp"
#include "rover_can_bus/can_manager/live/manager_parameter_table.hpp"
#include "rover_can_bus/can_manager/listen/bus_listener.hpp"
#include "rover_can_bus/can_manager/listen/driver_report.hpp"
#include "rover_can_bus/can_manager/manager_parameters.hpp"
#include "rover_can_bus/common/clock_time.hpp"
#include "rover_can_bus/can_manager/report/health_diagnostics.hpp"
#include "rover_can_bus/can_manager/report/health_log.hpp"
#include "rover_can_bus/can_manager/report/health_message.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_msgs/msg/can_health.hpp"

namespace rover_can_bus
{

using diagnostic_msgs::msg::DiagnosticArray;
using rover_msgs::msg::CanHealth;

class CanManagerNode : public rclcpp::Node
{
public:
  CanManagerNode()
  : rclcpp::Node("can_manager"), parameters_(*this)
  {
    build();
    live_ = std::make_unique<LiveParameters>(
      get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
      ManagerParameterTable::build(parameters_), parameters_.settings().restart_delay,
      [this](const std::string & name, const rclcpp::ParameterValue & value) {
        apply_live(name, value);
      },
      [this]() {rebuild();});
  }

  ~CanManagerNode() override
  {
    log_->flush();
  }

private:
  // Makes the parts from the settings, the first time and after a change of a restart value.
  void build()
  {
    const ManagerSettings & settings = parameters_.settings();
    monitor_ = std::make_unique<BusMonitor>(settings.monitor, settings.boards, steady_now());
    since_.assign(monitor_->boards().size(), now());
    listener_ = std::make_unique<BusListener>(*this, settings.socket, settings.listen);

    links_ = std::make_unique<RosDriverLinks>(
      *this, settings.get_state_service, settings.change_state_service,
      settings.set_boards_service);
    std::vector<std::string> names;
    for (const auto & board : monitor_->boards()) {
      names.push_back(board.spec.name);
    }
    controller_ = std::make_unique<Controller>(
      settings.control, names, *links_, [this](const std::string & text) {
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
        log_->row("command", "", "", nullptr, nullptr, text);
      });

    log_ = std::make_unique<HealthLog>(
      *this, settings.log_dir, settings.log_max_bytes, settings.log_files,
      settings.log_warn_period);

    health_ = create_publisher<CanHealth>(
      settings.health_topic,
      rclcpp::QoS(static_cast<std::size_t>(settings.health_depth)).reliable().transient_local());
    diagnostics_ = create_publisher<DiagnosticArray>(settings.diagnostics_topic,
      rclcpp::QoS(static_cast<std::size_t>(settings.diagnostics_depth)));
    listen_ = create_subscription<DiagnosticArray>(
      settings.diagnostics_topic,
      rclcpp::QoS(static_cast<std::size_t>(settings.listen_depth)),
      [this](DiagnosticArray::ConstSharedPtr msg) {on_diagnostics(*msg);});
    control_service_ = std::make_unique<ControlService>(
      *this, settings.control_service, settings.reset_service, *controller_, *monitor_, *log_,
      [this]() {return HealthMessage::bus_line(message(), settings_channel());},
      [this](double time) {judge(time);});

    make_poll_timer();
    make_publish_timer();
    make_rate_timer();
    const std::string log_path = log_->path();
    RCLCPP_INFO(
      get_logger(), "listening on %s for %zu boards%s%s", settings_channel().c_str(), names.size(),
      log_->enabled() ? ", log " : "", log_path.c_str());
  }

  void make_poll_timer()
  {
    poll_timer_ = create_wall_timer(
      period(parameters_.settings().poll_period), [this]() {poll_bus();});
  }

  void make_publish_timer()
  {
    publish_timer_ = create_wall_timer(
      period(1.0 / parameters_.settings().publish_rate), [this]() {publish();});
  }

  void make_rate_timer()
  {
    rate_timer_ = create_wall_timer(
      period(parameters_.settings().rate_period), [this]() {roll();});
  }

  // A live parameter was set: the settings and the parts that hold a copy take the new value.
  void apply_live(const std::string & name, const rclcpp::ParameterValue & value)
  {
    if (name == "restart_delay") {
      live_->set_restart_delay(value.get<double>());
    }
    parameters_.update(name, value);
    const ManagerSettings & settings = parameters_.settings();
    try {
      monitor_->set_good_before_healthy(settings.monitor.good_before_healthy);
      monitor_->set_timeouts(settings.boards);
      controller_->set_options(settings.control);
      log_->set_limits(settings.log_max_bytes, settings.log_files);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "live parameter %s not applied: %s", name.c_str(), error.what());
    }
    listener_->set_warn_period(settings.listen.warn_period);
    log_->set_warn_period(settings.log_warn_period);
    if (name == "poll_period") {
      make_poll_timer();
    } else if (name == "publish_rate") {
      make_publish_timer();
    } else if (name == "rate_period") {
      make_rate_timer();
    }
  }

  // A restart parameter was set and restart_delay has passed: every value is read again and the
  // parts are made anew. A value that is refused leaves the node as it was.
  void rebuild()
  {
    RCLCPP_INFO(get_logger(), "a parameter changed, rebuilding");
    try {
      parameters_.reload();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "restart refused, the node keeps running as before: %s",
        error.what());
      return;
    }
    log_->flush();
    poll_timer_.reset();
    publish_timer_.reset();
    rate_timer_.reset();
    control_service_.reset();
    listen_.reset();
    diagnostics_.reset();
    health_.reset();
    controller_.reset();
    links_.reset();
    listener_.reset();
    log_.reset();
    monitor_.reset();
    build();
  }

  const std::string & settings_channel() const {return parameters_.settings().socket.channel;}

  bool driver_alive(double time) const
  {
    return driver_heard_ >= 0.0 && time - driver_heard_ <= parameters_.settings().driver_timeout;
  }

  void poll_bus()
  {
    listener_->poll(steady_now(), *monitor_);
    const double time = steady_now();
    if (!driver_alive(time)) {
      controller_->driver_gone();
    }
    controller_->tick(time);
    judge(time);
  }

  void judge(double time)
  {
    for (std::size_t i = 0; i < monitor_->boards().size(); ++i) {
      monitor_->set_stopped(i, controller_->is_stopped(monitor_->boards()[i].spec.name));
    }
    const auto changes = monitor_->evaluate(time);
    for (const auto & change : changes) {
      const std::string & board = monitor_->boards()[change.board].spec.name;
      since_[change.board] = now();
      const std::string text = board + ": " + health_name(change.from) + " -> " +
        health_name(change.to) + " (" + change.reason + ")";
      if (change.to == Health::kUnhealthy || change.to == Health::kLost) {
        RCLCPP_WARN(get_logger(), "%s", text.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
      }
      log_->row("health", board, health_name(change.to), nullptr, nullptr, change.reason);
    }
    if (!changes.empty()) {
      log_->flush();
      publish();
    }
  }

  void roll()
  {
    monitor_->roll(steady_now());
    for (const auto & board : monitor_->boards()) {
      log_->row("counts", board.spec.name, health_name(board.health), &board.rx, &board.tx, "");
    }
    log_->flush();
  }

  void on_diagnostics(const DiagnosticArray & array)
  {
    const double time = steady_now();
    const std::string own = std::string(get_name()) + ": ";
    for (const auto & status : array.status) {
      if (status.name.rfind(own, 0) == 0) {
        continue;
      }
      if (status.name.rfind(parameters_.settings().driver_node + ": ", 0) == 0) {
        on_driver(status, rclcpp::Time(array.header.stamp, RCL_ROS_TIME), time);
      } else if (monitor_->index_of(status.hardware_id) >= 0) {
        // two nodes report a board, its sensor and its actuator side: the newest of each is kept
        decoders_.note(status.hardware_id, status.name, status.message, status.level, time);
      }
    }
  }

  void on_driver(
    const diagnostic_msgs::msg::DiagnosticStatus & status, const rclcpp::Time & stamp, double time)
  {
    driver_heard_ = time;
    driver_ = DriverReport::parse(status);
    if (stamp <= links_->changed()) {
      return;  // written before the last change took effect
    }
    controller_->report_stack(driver_.stack_stopped);
    if (driver_.has_gate) {
      controller_->report_gate(driver_.stopped);
    }
  }

  CanHealth message() const
  {
    const double time = steady_now();
    return HealthMessage::build(
      {*monitor_, *listener_, driver_, driver_alive(time), decoders_,
        parameters_.settings().driver_timeout, since_, time, now()});
  }

  void publish()
  {
    const CanHealth health = message();
    health_->publish(health);
    diagnostics_->publish(
      HealthDiagnostics::build(health, get_name(), settings_channel(), driver_.replaced));
  }

  ManagerParameters parameters_;
  std::unique_ptr<LiveParameters> live_;
  std::unique_ptr<BusMonitor> monitor_;
  std::vector<rclcpp::Time> since_;  // of each board's health
  std::unique_ptr<BusListener> listener_;
  std::unique_ptr<RosDriverLinks> links_;
  std::unique_ptr<Controller> controller_;
  std::unique_ptr<HealthLog> log_;

  double driver_heard_ = -1.0;
  DriverView driver_;
  DecoderNotes decoders_;

  rclcpp::Publisher<CanHealth>::SharedPtr health_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr listen_;
  std::unique_ptr<ControlService> control_service_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
};

}  // namespace rover_can_bus

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<rover_can_bus::CanManagerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("can_manager"), "bad parameter %s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
