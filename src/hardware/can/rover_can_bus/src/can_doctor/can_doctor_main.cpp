/// \file
/// can_doctor: the checklist of `rover can doctor`, from can/status or from the machine itself.
///
/// Run with `rover can doctor`, or `ros2 run rover_can_bus can_doctor`. It reads the latched
/// can/status once; when nothing arrives it runs the machine checks (interface, controller,
/// supply) itself and says that the supervisor was not there. It prints one PASS, WARN or FAIL
/// line with a fix each and exits 1 when a check failed. It publishes nothing and sends nothing to
/// the buses. It reads the files that rover_configs installs, as the supervisor's launch does.
#include <chrono>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_doctor/can_doctor.hpp"
#include "rover_can_bus/can_doctor/direct_rows.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/collectors/process_runner.hpp"
#include "rover_can_bus/can_supervisor/status/status_message.hpp"
#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"
#include "rover_can_bus/can_tools/config_files.hpp"
#include "rover_can_bus/can_tools/tool_parameters.hpp"

namespace rover_can_bus::doctor
{

namespace
{

using diagnostic_msgs::msg::DiagnosticArray;

/// Keeps the newest can/status.
class StatusListener : public rclcpp::Node
{
public:
  explicit StatusListener(const rclcpp::NodeOptions & options)
  : rclcpp::Node("can_doctor", options), parameters_(*this, false)
  {
    subscription_ = create_subscription<DiagnosticArray>(
      settings().status_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](DiagnosticArray::ConstSharedPtr message) {
        rows_ = supervisor::StatusRows::of(*message);
      });
  }

  const supervisor::SupervisorSettings & settings() const {return parameters_.settings();}

  /// The rows of can/status, none until one arrived.
  const std::optional<std::vector<supervisor::Row>> & rows() const {return rows_;}

private:
  supervisor::SupervisorParameters parameters_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr subscription_;
  std::optional<std::vector<supervisor::Row>> rows_;
};

}  // namespace

/// Prints the checklist of the CAN system and returns its exit code.
/**
 * \code{.cpp}
 * rover_can_bus::doctor::CanDoctorApp app(rover_can_bus::ConfigFiles::installed());
 * const int code = app.run();  // 1 when a check failed
 * \endcode
 */
class CanDoctorApp
{
public:
  explicit CanDoctorApp(const ConfigFiles & files)
  : tool_(files)
  {
  }

  /// Reads can/status for doctor_wait s, or checks the machine itself, and prints the verdicts.
  int run() const
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(tool_.parameters());
    const auto listener = std::make_shared<StatusListener>(options);
    const supervisor::SupervisorSettings & settings = listener->settings();
    std::optional<std::vector<supervisor::Row>> rows = read_status(listener, settings.doctor_wait);
    const bool direct = !rows.has_value();  // no supervisor: the machine checks only
    if (direct) {
      supervisor::ProcessRunner runner;
      supervisor::FileReader files;
      rows = DirectRows(
        settings.watches, settings.collectors, runner, files, tool_.supervisor()).rows();
    }
    const CanDoctor doctor(tool_.supervisor());
    const auto verdicts = doctor.verdicts(*rows, direct);
    for (const std::string & line : CanDoctor::lines(verdicts)) {
      std::cout << line << "\n";
    }
    return CanDoctor::exit_code(verdicts);
  }

private:
  static std::optional<std::vector<supervisor::Row>> read_status(
    const std::shared_ptr<StatusListener> & listener, double wait)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(listener);
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
    while (!listener->rows() && rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      executor.spin_once(std::chrono::milliseconds(100));
    }
    return listener->rows();
  }

  ToolParameters tool_;
};

}  // namespace rover_can_bus::doctor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 1;
  try {
    code = rover_can_bus::doctor::CanDoctorApp(rover_can_bus::ConfigFiles::installed()).run();
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
  }
  rclcpp::shutdown();
  return code;
}
