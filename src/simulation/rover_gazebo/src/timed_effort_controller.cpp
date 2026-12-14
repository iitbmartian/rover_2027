// The effort controller of the driven joints, with a command timeout.
//
// A forward command controller applies the last command for ever, so the wheels of a simulated
// rover kept turning after the adapter, or the bridge that gives it the clock, had died. This one
// commands zero torque once no command has arrived for `command_timeout` seconds of simulated time.
//
// That time is counted in control cycles, one per physics step. The time handed to update() is the
// node's clock, which comes over the bridge and stands still when the bridge has died.
#include <atomic>
#include <cmath>
#include <cstdint>

#include "effort_controllers/joint_group_effort_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rover_gazebo/command_watchdog.hpp"

namespace rover_gazebo
{

using controller_interface::CallbackReturn;
using controller_interface::return_type;

class TimedEffortController : public effort_controllers::JointGroupEffortController
{
public:
  CallbackReturn on_init() override
  {
    const auto result = JointGroupEffortController::on_init();
    if (result == CallbackReturn::SUCCESS) {
      rcl_interfaces::msg::ParameterDescriptor fixed;
      fixed.read_only = true;
      get_node()->declare_parameter<double>("command_timeout", 0.5, fixed);
    }
    return result;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override
  {
    const auto result = JointGroupEffortController::on_configure(previous);
    if (result != CallbackReturn::SUCCESS) {
      return result;
    }
    timeout_ = get_node()->get_parameter("command_timeout").as_double();
    if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
      RCLCPP_ERROR(get_node()->get_logger(), "command_timeout must be above zero");
      return CallbackReturn::ERROR;
    }
    // a second listener on the same topic, only to know when a usable command arrived
    arrivals_ = get_node()->create_subscription<forward_command_controller::CmdType>(
      "~/commands", rclcpp::SystemDefaultsQoS(),
      [this](const forward_command_controller::CmdType & msg) {
        if (msg.data.size() == command_interface_types_.size()) {
          ++received_;
        }
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override
  {
    watchdog_.reset(timeout_, received_);
    cycles_ = 0;
    applying_ = false;
    return JointGroupEffortController::on_activate(previous);
  }

  return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const double now = static_cast<double>(++cycles_) / get_update_rate();
    if (watchdog_.fresh(received_, now)) {
      applying_ = true;
      return JointGroupEffortController::update(time, period);
    }
    if (applying_) {
      applying_ = false;
      RCLCPP_WARN(get_node()->get_logger(), "no command for %.2f s, torque zero", timeout_);
    }
    for (auto & interface : command_interfaces_) {
      (void)interface.set_value(0.0);
    }
    return return_type::OK;
  }

private:
  rclcpp::Subscription<forward_command_controller::CmdType>::SharedPtr arrivals_;
  std::atomic<std::uint64_t> received_{0};
  CommandWatchdog watchdog_;
  double timeout_ = 0.5;
  std::uint64_t cycles_ = 0;
  bool applying_ = false;
};

}  // namespace rover_gazebo

PLUGINLIB_EXPORT_CLASS(
  rover_gazebo::TimedEffortController, controller_interface::ControllerInterface)
