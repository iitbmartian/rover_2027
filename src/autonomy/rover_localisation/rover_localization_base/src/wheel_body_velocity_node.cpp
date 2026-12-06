// Publish the body velocity fitted to the four wheels, and report when there is none.
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_localization_base/body_fit.hpp"
#include "rover_localization_base/geometry.hpp"
#include "rover_localization_base/parameter_guard.hpp"

namespace rover_localization_base
{

class WheelBodyVelocityNode : public rclcpp::Node
{
public:
  explicit WheelBodyVelocityNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("wheel_body_velocity", options)
  {
    declare_parameter<std::string>("kinematics_file", default_geometry_path());
    declare_parameter<double>("publish_rate", 50.0);  // Hz
    declare_parameter<std::string>("child_frame_id", "base_footprint");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<double>("max_sample_age", kMaxSampleAge);  // s
    declare_parameter<double>("report_period", 0.5);  // s between diagnostics messages
    declare_parameter<double>("max_output_gap", 0.5);  // s without output is an error
    const std::vector<std::string> numbers = {
      "publish_rate", "max_sample_age", "report_period", "max_output_gap"};
    guard_ = std::make_unique<ParameterGuard>(
      *this, numbers, std::set<std::string>{}, std::set<std::string>(numbers.begin(), numbers.end()),
      std::set<std::string>{"publish_rate", "kinematics_file", "max_sample_age", "report_period"});
    const auto wheels = load_wheels(get_parameter("kinematics_file").as_string());
    fit_ = std::make_unique<BodyFit>(wheels.stations, get_parameter("max_sample_age").as_double());
    pub_ = create_publisher<nav_msgs::msg::Odometry>("wheel_odom/body", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    for (size_t i = 0; i < kWheels.size(); ++i) {
      subs_[i] = create_subscription<nav_msgs::msg::Odometry>(
        std::string(kWheels[i]) + "/odom_relayed", 10,
        [this, i](nav_msgs::msg::Odometry::SharedPtr msg) {on_wheel(i, *msg);});
    }
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / get_parameter("publish_rate").as_double()),
      [this] {step();});
    // real time, so that a stopped /clock is still reported
    report_timer_ = create_wall_timer(
      std::chrono::duration<double>(get_parameter("report_period").as_double()), [this] {report();});
  }

private:
  double now() {return get_clock()->now().nanoseconds() * 1e-9;}

  void on_wheel(size_t wheel, const nav_msgs::msg::Odometry & msg)
  {
    stamps_[wheel] = msg.header.stamp;
    const auto & c = msg.twist.covariance;
    fit_->add(
      wheel,
      {msg.twist.twist.linear.x, msg.twist.twist.linear.y, c[0], c[7],
        msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, now()});
  }

  void step()
  {
    const auto body = fit_->step(now());
    if (!body) {
      return;
    }
    nav_msgs::msg::Odometry out;
    out.header.stamp = stamps_[body->newest];
    out.header.frame_id = get_parameter("odom_frame").as_string();
    out.child_frame_id = get_parameter("child_frame_id").as_string();
    out.twist.twist.linear.x = body->vx;
    out.twist.twist.linear.y = body->vy;
    out.twist.twist.angular.z = body->wz;
    out.twist.covariance = body->covariance;
    pub_->publish(out);
    published_ = std::chrono::steady_clock::now();
    has_published_ = true;
  }

  // Why there is no body velocity, or an empty text.
  std::string problem()
  {
    const auto silent = fit_->silent(now());
    if (!silent.empty()) {
      std::string text = "no wheel data from ";
      for (size_t i = 0; i < silent.size(); ++i) {
        text += (i ? ", " : "") + std::string(kWheels[silent[i]]);
      }
      return text;
    }
    const std::chrono::duration<double> since = std::chrono::steady_clock::now() - published_;
    if (!has_published_ || since.count() > get_parameter("max_output_gap").as_double()) {
      return "no body velocity: wheel stamps apart, values not finite, or clock stopped";
    }
    return "";
  }

  void report()
  {
    const auto why = problem();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = std::string(get_name()) + ": wheel data";
    status.level = why.empty() ? diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = why.empty() ? "all four wheels" : why;
    diagnostic_msgs::msg::DiagnosticArray out;
    out.status.push_back(status);
    out.header.stamp = get_clock()->now();
    diagnostics_->publish(out);
  }

  std::unique_ptr<BodyFit> fit_;
  std::unique_ptr<ParameterGuard> guard_;
  std::array<builtin_interfaces::msg::Time, 4> stamps_;
  std::chrono::steady_clock::time_point published_;
  bool has_published_ = false;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  std::array<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr, 4> subs_;
  rclcpp::TimerBase::SharedPtr timer_, report_timer_;
};

}  // namespace rover_localization_base

RCLCPP_COMPONENTS_REGISTER_NODE(rover_localization_base::WheelBodyVelocityNode)
