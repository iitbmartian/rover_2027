// Pass the IMU on to imu_relay with the covariances the filter is tuned for.
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_localization_base/imu_covariance.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace rover_localization_base
{

class CovarianceRelayNode : public rclcpp::Node
{
public:
  explicit CovarianceRelayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("covariance_relay", options)
  {
    const auto topic = declare_parameter<std::string>("imu_topic", "imu/data");
    // diagonals of the covariances the filter is given
    orientation_ = variances("orientation_variance", {0.1, 0.1, 0.05});
    angular_velocity_ = variances("angular_velocity_variance", {0.01, 0.01, 0.01});
    linear_acceleration_ = variances("linear_acceleration_variance", {0.01, 0.01, 0.01});
    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu_relay", 10);
    sub_ = create_subscription<sensor_msgs::msg::Imu>(
      topic, 10, [this](sensor_msgs::msg::Imu::SharedPtr msg) {
        std::array<double, 9> received;
        std::copy(msg->orientation_covariance.begin(), msg->orientation_covariance.end(),
          received.begin());
        msg->orientation_covariance = orientation_covariance(received, orientation_);
        msg->angular_velocity_covariance = angular_velocity_;
        msg->linear_acceleration_covariance = linear_acceleration_;
        pub_->publish(*msg);
      });
  }

private:
  Covariance3 variances(const std::string & name, const std::vector<double> & fallback)
  {
    const auto given = declare_parameter<std::vector<double>>(name, fallback);
    if (given.size() != 3) {
      throw std::invalid_argument("parameter " + name + " must be three variances");
    }
    for (double v : given) {
      if (!std::isfinite(v) || v < 0.0) {
        throw std::invalid_argument("parameter " + name + " must be three variances, not negative");
      }
    }
    return diagonal(given[0], given[1], given[2]);
  }

  Covariance3 orientation_, angular_velocity_, linear_acceleration_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

}  // namespace rover_localization_base

RCLCPP_COMPONENTS_REGISTER_NODE(rover_localization_base::CovarianceRelayNode)
