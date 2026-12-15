// Holds the rocker suspension with joint torques, by the law in rocker_coupler.hpp.
//
// This runs inside the controller manager, in the simulator's own update loop, so it reads the
// joints and writes the torques with no topic in between. Over a topic the torques arrived late on
// a busy computer and shook the suspension.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/bool.hpp"
#include "yaml-cpp/yaml.h"

#include "rover_gazebo/rocker_coupler.hpp"

namespace rover_gazebo
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

class RockerHoldController : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override
  {
    auto node = get_node();
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;  // only read at start, so a later set must fail, not be ignored
    node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{}, fixed);
    node->declare_parameter<std::string>("kinematics_file", "", fixed);
    node->declare_parameter<double>("stiffness", 8000.0);
    node->declare_parameter<double>("damping", 50.0);
    node->declare_parameter<double>("max_torque", 400.0);
    node->declare_parameter<double>("max_torque_rate", 1.0e6);
    node->declare_parameter<double>("velocity_filter_tau", 0.0);
    node->declare_parameter<bool>("capture_rest", true, fixed);
    node->declare_parameter<double>("rest_capture_delay", 2.5, fixed);
    // checked before a change is accepted, applied only once it has been
    check_handle_ = node->add_on_set_parameters_callback(check_gains);
    apply_handle_ = node->add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &) {hand_over_gains();});
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    return interfaces("effort");
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    auto config = interfaces("position");
    const auto velocity = interfaces("velocity");
    config.names.insert(config.names.end(), velocity.names.begin(), velocity.names.end());
    return config;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto node = get_node();
    joints_ = node->get_parameter("joints").as_string_array();
    if (joints_.size() != kJoints) {
      RCLCPP_ERROR(node->get_logger(), "joints must list %zu rockers", kJoints);
      return CallbackReturn::ERROR;
    }
    capture_rest_ = node->get_parameter("capture_rest").as_bool();
    capture_delay_ = node->get_parameter("rest_capture_delay").as_double();
    std::string why = value_problem("rest_capture_delay", capture_delay_);
    for (const auto & field : kGainFields) {
      if (why.empty()) {
        why = value_problem(field.name, node->get_parameter(field.name).as_double());
      }
    }
    if (!why.empty()) {
      RCLCPP_ERROR(node->get_logger(), "%s", why.c_str());
      return CallbackReturn::ERROR;
    }
    hand_over_gains();

    std::string file = node->get_parameter("kinematics_file").as_string();
    if (file.empty()) {
      file = ament_index_cpp::get_package_share_directory("rover_description") +
        "/config/rover_kinematics.yaml";
    }
    try {
      coupler_ = std::make_unique<RockerCoupler>(load_constraints(file));
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node->get_logger(), "geometry file %s: %s", file.c_str(), e.what());
      return CallbackReturn::ERROR;
    }
    // transient local, so a late listener still learns that the suspension holds
    holding_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      "~/holding", rclcpp::QoS(1).transient_local().reliable());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    first_update_ = true;
    announced_ = false;
    return CallbackReturn::SUCCESS;
  }

  return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    Values pos{};
    Values vel{};
    bool usable = true;
    for (std::size_t i = 0; i < kJoints; ++i) {
      const auto p = state_interfaces_[i].get_optional();
      const auto v = state_interfaces_[kJoints + i].get_optional();
      pos[i] = p.value_or(std::nan(""));
      vel[i] = v.value_or(std::nan(""));
      usable = usable && std::isfinite(pos[i]) && std::isfinite(vel[i]);
    }
    if (!usable) {
      // a bad reading gives no new torque: the last one is kept
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "a rocker reading is not finite");
      write(coupler_->last_torque());
      return return_type::OK;
    }
    if (!coupler_->has_rest()) {
      if (!capture_rest_) {
        coupler_->set_rest_to_zero();
      } else {
        if (first_update_) {
          first_update_ = false;
          first_seen_ = time;
        }
        if ((time - first_seen_).seconds() < capture_delay_) {
          write(Values{});
          return return_type::OK;
        }
        coupler_->capture(pos);
        RCLCPP_INFO(get_node()->get_logger(), "rest pose captured");
      }
    }
    write(coupler_->step(pos, vel, period.seconds(), *gains_.readFromRT()));
    if (!announced_) {
      announced_ = true;
      std_msgs::msg::Bool msg;
      msg.data = true;
      holding_pub_->publish(msg);
    }
    return return_type::OK;
  }

private:
  static rcl_interfaces::msg::SetParametersResult check_gains(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    for (const auto & parameter : parameters) {
      for (const auto & field : kGainFields) {
        if (result.reason.empty() && parameter.get_name() == field.name) {
          result.reason = value_problem(field.name, parameter.as_double());
        }
      }
    }
    result.successful = result.reason.empty();
    return result;
  }

  // through a realtime buffer, so update() never waits for a parameter change
  void hand_over_gains()
  {
    Gains gains{};
    for (const auto & field : kGainFields) {
      gains.*field.member = get_node()->get_parameter(field.name).as_double();
    }
    gains_.writeFromNonRT(gains);
  }

  InterfaceConfiguration interfaces(const std::string & kind) const
  {
    InterfaceConfiguration config;
    config.type = interface_configuration_type::INDIVIDUAL;
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/" + kind);
    }
    return config;
  }

  void write(const Values & torque)
  {
    for (std::size_t i = 0; i < kJoints; ++i) {
      (void)command_interfaces_[i].set_value(torque[i]);
    }
  }

  std::vector<Constraint> load_constraints(const std::string & file) const
  {
    const YAML::Node coupling = YAML::LoadFile(file)["rover"]["coupling"];
    const auto index = [this](const std::string & name) {
        for (std::size_t i = 0; i < joints_.size(); ++i) {
          if (joints_[i] == name) {
            return i;
          }
        }
        throw std::runtime_error("joint " + name + " is not in the joints list");
      };
    std::vector<Constraint> out;
    if (!coupling["four_bar"]) {
      const auto leader = index(coupling["leader"].as<std::string>());
      for (const auto & follower : coupling["followers"]) {
        out.push_back(
          {index(follower.first.as<std::string>()), leader, follower.second.as<double>()});
      }
      return out;
    }
    for (const char * side : {"left", "right"}) {
      const YAML::Node bar = coupling["four_bar"][side];
      out.push_back(
        {index(bar["rear"].as<std::string>()), index(bar["front"].as<std::string>()),
          bar["ratio"].as<double>()});
    }
    const YAML::Node diff = coupling["differential"]["joints"];
    out.push_back({index(diff[0].as<std::string>()), index(diff[1].as<std::string>()), -1.0});
    return out;
  }

  std::vector<std::string> joints_;
  realtime_tools::RealtimeBuffer<Gains> gains_;
  rclcpp_lifecycle::LifecycleNode::OnSetParametersCallbackHandle::SharedPtr check_handle_;
  rclcpp_lifecycle::LifecycleNode::PostSetParametersCallbackHandle::SharedPtr apply_handle_;
  bool capture_rest_ = true;
  double capture_delay_ = 2.5;
  std::unique_ptr<RockerCoupler> coupler_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr holding_pub_;
  rclcpp::Time first_seen_{0, 0, RCL_ROS_TIME};
  bool first_update_ = true;
  bool announced_ = false;
};

}  // namespace rover_gazebo

PLUGINLIB_EXPORT_CLASS(rover_gazebo::RockerHoldController, controller_interface::ControllerInterface)
