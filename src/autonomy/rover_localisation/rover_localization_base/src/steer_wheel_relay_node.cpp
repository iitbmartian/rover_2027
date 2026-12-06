// Turn one wheel's <wheel>/steer_encoder into its body velocity on <wheel>/odom_relayed.
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_localization_base/geometry.hpp"
#include "rover_localization_base/parameter_guard.hpp"
#include "rover_localization_base/wheel_velocity.hpp"
#include "rover_msgs/msg/wheel_noise_mode.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rover_localization_base
{

class SteerWheelRelayNode : public rclcpp::Node
{
public:
  explicit SteerWheelRelayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("steer_wheel_relay", options)
  {
    declare_parameter<std::string>("kinematics_file", default_geometry_path());
    const auto wheels = load_wheels(get_parameter("kinematics_file").as_string());
    declare_parameter<std::string>("wheel", "wheel_fl");
    declare_parameter<double>("wheel_radius", wheels.radius);  // m
    declare_parameter<double>("noise_mean", 0.0);  // rad/s, added to the drive rate
    declare_parameter<double>("noise_stddev", 0.0);  // rad/s, added to the drive rate
    declare_parameter<double>("steer_noise_stddev", 0.0);  // rad, added to the steering angle
    declare_parameter<std::string>("child_frame_id", "base_footprint");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<double>("velocity_variance_floor", kVelocityVarianceFloor);  // (m/s)^2
    declare_parameter<double>("steer_variance_floor", kSteerVarianceFloor);  // rad^2
    declare_parameter<double>("vz_variance", kVzVariance);  // (m/s)^2
    declare_parameter<double>("noise_mode_max_speed", kNoiseModeMaxSpeed);  // m/s
    const std::vector<std::string> own = {
      "velocity_variance_floor", "steer_variance_floor", "vz_variance", "noise_mode_max_speed"};
    std::vector<std::string> checked = {
      "noise_mean", "noise_stddev", "steer_noise_stddev", "wheel_radius"};
    checked.insert(checked.end(), own.begin(), own.end());
    std::set<std::string> fixed = {"wheel", "kinematics_file"};
    fixed.insert(own.begin(), own.end());
    guard_ = std::make_unique<ParameterGuard>(
      *this, checked, std::set<std::string>{"noise_mean"}, std::set<std::string>{"wheel_radius"},
      fixed);
    wheel_ = get_parameter("wheel").as_string();
    bool known = false;
    for (const char * w : kWheels) {
      known = known || wheel_ == w;
    }
    if (!known) {
      throw std::invalid_argument("parameter wheel must be one of the four wheels, got " + wheel_);
    }
    model_ = std::make_unique<WheelVelocity>(
      std::random_device{}(), get_parameter("velocity_variance_floor").as_double(),
      get_parameter("noise_mode_max_speed").as_double(),
      get_parameter("steer_variance_floor").as_double());
    pub_ = create_publisher<nav_msgs::msg::Odometry>(wheel_ + "/odom_relayed", 10);
    encoder_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      wheel_ + "/steer_encoder", 10,
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {on_encoder(*msg);});
    noise_sub_ = create_subscription<rover_msgs::msg::WheelNoiseMode>(
      wheel_ + "/noise_mode", 10,
      [this](rover_msgs::msg::WheelNoiseMode::SharedPtr msg) {on_noise_mode(*msg);});
  }

private:
  void on_noise_mode(const rover_msgs::msg::WheelNoiseMode & msg)
  {
    const auto why = model_->set_noise_mode(msg.noisy_mode, msg.mean, msg.stddev);
    if (!why.empty()) {
      RCLCPP_ERROR(get_logger(), "%s: noise mode refused, %s", wheel_.c_str(), why.c_str());
    } else if (msg.noisy_mode) {
      RCLCPP_INFO(get_logger(), "%s: noise mode on, mean %f, stddev %f", wheel_.c_str(), msg.mean,
        msg.stddev);
    } else {
      RCLCPP_INFO(get_logger(), "%s: noise mode off", wheel_.c_str());
    }
  }

  void on_encoder(const sensor_msgs::msg::JointState & msg)
  {
    // name = ["drive", "steer"]
    if (msg.velocity.size() < 1 || msg.position.size() < 2) {
      return;
    }
    const auto s = model_->step(
      msg.velocity[0], msg.position[1], get_parameter("wheel_radius").as_double(),
      get_parameter("noise_mean").as_double(), get_parameter("noise_stddev").as_double(),
      get_parameter("steer_noise_stddev").as_double());
    nav_msgs::msg::Odometry out;
    out.header.stamp = msg.header.stamp;
    out.header.frame_id = get_parameter("odom_frame").as_string();
    out.child_frame_id = get_parameter("child_frame_id").as_string();
    out.twist.twist.linear.x = s.vx;
    out.twist.twist.linear.y = s.vy;
    out.twist.covariance =
      twist_covariance(s.var_x, s.var_y, s.cov_xy, get_parameter("vz_variance").as_double());
    pub_->publish(out);
  }

  std::string wheel_;
  std::unique_ptr<WheelVelocity> model_;
  std::unique_ptr<ParameterGuard> guard_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr encoder_sub_;
  rclcpp::Subscription<rover_msgs::msg::WheelNoiseMode>::SharedPtr noise_sub_;
};

}  // namespace rover_localization_base

RCLCPP_COMPONENTS_REGISTER_NODE(rover_localization_base::SteerWheelRelayNode)
