// Takes the parameter changes of a node: checks each new value, applies live ones at once and
// asks for one restart after a change of a restart one. Needs rclcpp. It holds no names of its
// own: the table of entries comes from the node.
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/timer.hpp"
#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_bus
{

// A change of a parameter that is not in the table, or whose check gives a reason, is refused
// with that reason. An accepted live value goes to apply(name, value) as soon as it is set. An
// accepted restart value (one that differs from the value before) arms one timer of
// restart_delay seconds; changes that come before it ends share its one restart() call.
// The callbacks are called from the node's executor.
//
// Example (inside a node's constructor):
//   live_ = std::make_unique<LiveParameters>(
//     get_node_parameters_interface(), get_node_base_interface(), get_node_timers_interface(),
//     entries, 0.5,
//     [this](const std::string & name, const rclcpp::ParameterValue & value) {use(name, value);},
//     [this]() {restart();});
class LiveParameters
{
public:
  using Apply = std::function<void(const std::string &, const rclcpp::ParameterValue &)>;
  using Restart = std::function<void()>;

  // Every entry must be declared by the node before this is built: their values at that time
  // are what a later change is compared with.
  LiveParameters(
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
    std::vector<ParameterEntry> entries, double restart_delay, Apply apply, Restart restart);

  // Replaces the table and the values a change is compared with, for a node that read its
  // parameters again in restart(): a name left out is refused from then on. Called from the
  // restart callback, on the executor that runs the parameter callbacks.
  void set_entries(std::vector<ParameterEntry> entries);

  // The delay of the next restart request. A request that is armed keeps its delay.
  void set_restart_delay(double seconds);

  // True from the first restart value changed until restart() is called.
  bool restart_pending() const;

private:
  rcl_interfaces::msg::SetParametersResult validate(const std::vector<rclcpp::Parameter> & changed);
  void take(const std::vector<rclcpp::Parameter> & changed);
  void arm();
  void fire();

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base_;
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers_;
  std::map<std::string, ParameterEntry> entries_;
  std::map<std::string, rclcpp::ParameterValue> known_;  // the values before a change
  Apply apply_;
  Restart restart_;

  mutable std::mutex mutex_;
  double delay_;
  double timer_delay_ = 0.0;
  bool armed_ = false;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_handle_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr take_handle_;
};

}  // namespace rover_can_bus
