// Split the drive stack's joint states into one drive and steer stream per wheel.
// mobility/joint_states is the same on every target, the outputs are <wheel>/steer_encoder.
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_localization_base/geometry.hpp"
#include "rover_localization_base/parameter_guard.hpp"
#include "rover_localization_base/wheel_split.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace rover_localization_base
{

class SteerWheelSplitterNode : public rclcpp::Node
{
public:
  explicit SteerWheelSplitterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("steer_wheel_splitter", options)
  {
    declare_parameter<std::string>("kinematics_file", default_geometry_path());
    declare_parameter<double>("min_dt", kMinDt);  // s between two outputs of one wheel
    declare_parameter<std::string>("frame_id", "base_footprint");
    guard_ = std::make_unique<ParameterGuard>(
      *this, std::vector<std::string>{"min_dt"}, std::set<std::string>{}, std::set<std::string>{},
      std::set<std::string>{"kinematics_file", "min_dt", "frame_id"});
    const auto wheels = load_wheels(get_parameter("kinematics_file").as_string());
    splitter_ = std::make_unique<EncoderSplitter>(wheels.stations,
        get_parameter("min_dt").as_double());
    frame_id_ = get_parameter("frame_id").as_string();
    for (size_t i = 0; i < kWheels.size(); ++i) {
      pubs_[i] = create_publisher<sensor_msgs::msg::JointState>(
        std::string(kWheels[i]) + "/steer_encoder", 10);
    }
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "mobility/joint_states", 10,
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {on_joints(*msg);});
  }

private:
  void on_joints(const sensor_msgs::msg::JointState & msg)
  {
    const double stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    const auto wheels = splitter_->step(msg.name, msg.position, msg.velocity, stamp);
    for (const auto & joint : splitter_->missing()) {
      if (warned_.insert(joint).second) {
        RCLCPP_WARN(get_logger(), "joint %s is not in mobility/joint_states", joint.c_str());
      }
    }
    for (const auto & w : wheels) {
      sensor_msgs::msg::JointState out;
      out.name = {"drive", "steer"};
      out.header.stamp = msg.header.stamp;
      out.header.frame_id = frame_id_;
      out.position = {w.drive_position, w.steer_position};
      out.velocity = {w.drive_velocity, w.steer_velocity};
      pubs_[w.wheel]->publish(out);
    }
  }

  std::unique_ptr<EncoderSplitter> splitter_;
  std::unique_ptr<ParameterGuard> guard_;
  std::string frame_id_;
  std::set<std::string> warned_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr, 4> pubs_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

}  // namespace rover_localization_base

RCLCPP_COMPONENTS_REGISTER_NODE(rover_localization_base::SteerWheelSplitterNode)
