// The services of the manager: the control service (status, start, stop, restart) and the one that
// resets the counters. Needs rclcpp.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_manager/control/controller.hpp"
#include "rover_can_bus/can_manager/health/bus_monitor.hpp"
#include "rover_can_bus/can_manager/report/health_log.hpp"
#include "rover_msgs/srv/can_control.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rover_can_bus
{

// A status request is answered at once from the monitor. Start, stop and restart go to the
// Controller, which answers when the driver has: the answer is sent from there, later.
//
// Example (inside the node's constructor):
//   control_service_ = std::make_unique<ControlService>(
//     *this, settings.control_service, settings.reset_service, *controller_, *monitor_, *log_,
//     [this]() {return bus_line();}, [this](double time) {judge(time);});
class ControlService
{
public:
  // bus_line: the first line of a status answer. judge: lets the health show the result of a
  // command before the caller hears of it.
  ControlService(
    rclcpp::Node & node, const std::string & control_name, const std::string & reset_name,
    Controller & controller, BusMonitor & monitor, HealthLog & log,
    std::function<std::string()> bus_line, std::function<void(double)> judge);

private:
  using CanControl = rover_msgs::srv::CanControl;

  void on_control(
    std::shared_ptr<rclcpp::Service<CanControl>> service,
    std::shared_ptr<rmw_request_id_t> header, const CanControl::Request & request);

  rclcpp::Node & node_;
  Controller & controller_;
  BusMonitor & monitor_;
  HealthLog & log_;
  const std::function<std::string()> bus_line_;
  const std::function<void(double)> judge_;
  rclcpp::Service<CanControl>::SharedPtr control_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
};

}  // namespace rover_can_bus
