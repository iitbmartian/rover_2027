#include "rover_can_bus/parameters/live_parameters.hpp"

#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/create_timer.hpp"

namespace rover_can_bus
{

LiveParameters::LiveParameters(
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters,
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
  rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
  std::vector<ParameterEntry> entries, double restart_delay, Apply apply, Restart restart)
: base_(std::move(base)), timers_(std::move(timers)), apply_(std::move(apply)),
  restart_(std::move(restart)), delay_(restart_delay), parameters_(std::move(parameters))
{
  set_entries(std::move(entries));
  validate_handle_ = parameters_->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changed) {return validate(changed);});
  take_handle_ = parameters_->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changed) {take(changed);});
}

void LiveParameters::set_entries(std::vector<ParameterEntry> entries)
{
  entries_.clear();
  known_.clear();
  for (auto & entry : entries) {
    const std::string name = entry.name;
    rclcpp::Parameter current;
    if (parameters_->get_parameter(name, current)) {
      known_[name] = current.get_parameter_value();
    }
    entries_.emplace(name, std::move(entry));
  }
}

void LiveParameters::set_restart_delay(double seconds)
{
  std::lock_guard<std::mutex> lock(mutex_);
  delay_ = seconds;
}

bool LiveParameters::restart_pending() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return armed_;
}

rcl_interfaces::msg::SetParametersResult LiveParameters::validate(
  const std::vector<rclcpp::Parameter> & changed)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : changed) {
    const auto found = entries_.find(parameter.get_name());
    if (found == entries_.end()) {
      result.successful = false;
      result.reason = parameter.get_name() + ": is not a parameter of this node";
      return result;
    }
    const std::string why = found->second.check(parameter.get_parameter_value());
    if (!why.empty()) {
      result.successful = false;
      result.reason = why;
      return result;
    }
  }
  return result;
}

void LiveParameters::take(const std::vector<rclcpp::Parameter> & changed)
{
  bool restart_wanted = false;
  for (const auto & parameter : changed) {
    const auto found = entries_.find(parameter.get_name());
    if (found == entries_.end()) {
      continue;
    }
    const rclcpp::ParameterValue value = parameter.get_parameter_value();
    const auto before = known_.find(parameter.get_name());
    const bool same = before != known_.end() && before->second == value;
    known_[parameter.get_name()] = value;
    if (same) {
      continue;
    }
    if (found->second.kind == ParameterKind::kLive) {
      apply_(parameter.get_name(), value);
    } else {
      restart_wanted = true;
    }
  }
  if (restart_wanted) {
    arm();
  }
}

void LiveParameters::arm()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (armed_) {
    return;  // the pending restart takes this change too
  }
  armed_ = true;
  if (timer_ && timer_delay_ == delay_) {
    timer_->reset();
    return;
  }
  timer_delay_ = delay_;
  timer_ = rclcpp::create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(delay_)),
    [this]() {fire();}, nullptr, base_.get(), timers_.get());
}

void LiveParameters::fire()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!armed_) {
      return;
    }
    timer_->cancel();
    armed_ = false;
  }
  restart_();
}

}  // namespace rover_can_bus
