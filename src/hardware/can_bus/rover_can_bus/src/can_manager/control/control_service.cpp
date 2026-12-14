#include "rover_can_bus/can_manager/control/control_service.hpp"

#include <utility>

#include "rover_can_bus/can_manager/control/board_names.hpp"
#include "rover_can_bus/can_manager/health/board_lines.hpp"
#include "rover_can_bus/common/clock_time.hpp"

namespace rover_can_bus
{

using rover_msgs::srv::CanControl;
using std_srvs::srv::Trigger;

ControlService::ControlService(
  rclcpp::Node & node, const std::string & control_name, const std::string & reset_name,
  Controller & controller, BusMonitor & monitor, HealthLog & log,
  std::function<std::string()> bus_line, std::function<void(double)> judge)
: node_(node), controller_(controller), monitor_(monitor), log_(log),
  bus_line_(std::move(bus_line)), judge_(std::move(judge))
{
  control_ = node.create_service<CanControl>(
    control_name,
    [this](
      std::shared_ptr<rclcpp::Service<CanControl>> service,
      std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<CanControl::Request> request) {
      on_control(service, header, *request);
    });
  reset_ = node.create_service<Trigger>(
    reset_name,
    [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {
      monitor_.reset_counts();
      log_.row("command", "", "", nullptr, nullptr, "counters reset");
      response->success = true;
      response->message = "counters reset";
    });
}

void ControlService::on_control(
  std::shared_ptr<rclcpp::Service<CanControl>> service,
  std::shared_ptr<rmw_request_id_t> header, const CanControl::Request & request)
{
  const auto reply = [service, header](bool success, const std::string & text) {
      CanControl::Response response;
      response.success = success;
      response.message = text;
      service->send_response(*header, response);
    };
  if (request.action == "status") {
    const std::string wrong = controller_.unknown(request.boards);
    reply(
      wrong.empty(), !wrong.empty() ? wrong :
      bus_line_() + "\n" + board_lines(monitor_, request.boards, steady_now()));
    return;
  }
  const std::string asked = request.action + " " +
    (request.boards.empty() ? "all" : join_names(request.boards));
  log_.row("command", "", "", nullptr, nullptr, asked);
  controller_.command(
    request.action, request.boards, steady_now(),
    [this, reply, asked](bool success, const std::string & text) {
      if (success) {
        RCLCPP_INFO(node_.get_logger(), "%s", text.c_str());
      } else {
        RCLCPP_WARN(node_.get_logger(), "%s", text.c_str());
      }
      log_.row("command", "", success ? "done" : "failed", nullptr, nullptr, asked + ": " + text);
      log_.flush();
      judge_(steady_now());  // health shows the result before the caller hears of it
      reply(success, text);
    });
}

}  // namespace rover_can_bus
