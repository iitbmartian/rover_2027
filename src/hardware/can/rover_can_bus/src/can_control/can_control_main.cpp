/// \file
/// can_control: asks can_manager to start, stop, restart or describe the CAN bus. `rover can`
/// runs it, or run `ros2 run rover_can_bus can_control {start|stop|restart|status} [boards ...]
/// [--service <name>]`.
///
/// It prints the manager's answer and exits 0 on a success and 1 on a failure, a missing service
/// or no answer. It reads the files that rover_configs installs, as the supervisor's launch does.
#include <chrono>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_control/control_arguments.hpp"
#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"
#include "rover_can_bus/can_tools/config_files.hpp"
#include "rover_can_bus/can_tools/tool_parameters.hpp"
#include "rover_msgs/srv/can_control.hpp"

namespace rover_can_bus
{

/// Sends one CanControl request and prints the answer.
/**
 * \code{.cpp}
 * rover_can_bus::CanControlApp app(rover_can_bus::ConfigFiles::installed());
 * const int code = app.run(rover_can_bus::ControlArguments::parse({"status"}));
 * \endcode
 */
class CanControlApp
{
public:
  explicit CanControlApp(const ConfigFiles & files)
  : tool_(files)
  {
  }

  /// Returns the exit code: 0 for a success of the manager, 1 otherwise.
  int run(const ControlArguments & arguments) const
  {
    using CanControl = rover_msgs::srv::CanControl;
    rclcpp::NodeOptions options;
    options.parameter_overrides(tool_.parameters());
    const auto node = std::make_shared<rclcpp::Node>("can_control", options);
    const supervisor::SupervisorParameters parameters(*node, false);
    const supervisor::SupervisorSettings & settings = parameters.settings();
    if (arguments.service.empty() && settings.watches.empty()) {
      throw std::runtime_error("no bus of configs/can/buses.yaml has boards");
    }
    const std::string service =
      arguments.service.empty() ? settings.watches.front().control_service : arguments.service;
    const auto client = node->create_client<CanControl>(service);
    if (!client->wait_for_service(std::chrono::duration<double>(settings.control_wait))) {
      std::cerr << "no service " << client->get_service_name() << ": is can_manager running?\n";
      return 1;
    }
    auto request = std::make_shared<CanControl::Request>();
    request->action = arguments.action;
    request->boards = arguments.boards;
    auto pending = client->async_send_request(request);
    const auto done = rclcpp::spin_until_future_complete(
      node, pending.future, std::chrono::duration<double>(settings.control_answer));
    if (done != rclcpp::FutureReturnCode::SUCCESS) {
      std::cerr << "can_manager did not answer\n";
      return 1;
    }
    const auto response = pending.future.get();
    std::cout << without_trailing_space(response->message) << "\n";
    return response->success ? 0 : 1;
  }

private:
  static std::string without_trailing_space(std::string text)
  {
    text.erase(text.find_last_not_of(" \t\n\r\f\v") + 1);
    return text;
  }

  ToolParameters tool_;
};

}  // namespace rover_can_bus

int main(int argc, char ** argv)
{
  const std::vector<std::string> words = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const std::vector<std::string> given(words.begin() + 1, words.end());
  for (const std::string & word : given) {
    if (word == "-h" || word == "--help") {
      std::cout << rover_can_bus::ControlArguments::usage() << "\n";
      rclcpp::shutdown();
      return 0;
    }
  }
  rover_can_bus::ControlArguments arguments;
  try {
    arguments = rover_can_bus::ControlArguments::parse(given);
  } catch (const std::invalid_argument & error) {
    const std::string usage = rover_can_bus::ControlArguments::usage();
    std::cerr << usage.substr(0, usage.find('\n')) << "\n"
              << "can_control: error: " << error.what() << "\n";
    rclcpp::shutdown();
    return 2;
  }
  int code = 1;
  try {
    code = rover_can_bus::CanControlApp(rover_can_bus::ConfigFiles::installed()).run(arguments);
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
  }
  rclcpp::shutdown();
  return code;
}
