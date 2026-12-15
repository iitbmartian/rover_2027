// Pass the GPS fix on to gps_relay, with a covariance when the source sends none. The first one it
// passes on is the average of several, which becomes the origin of the GPS odometry.
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_localization_base/gps_covariance.hpp"
#include "rover_localization_base/gps_origin.hpp"
#include "rover_localization_base/parameter_guard.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

namespace rover_localization_base
{

class GpsRelayNode : public rclcpp::Node
{
public:
  explicit GpsRelayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("gps_relay", options)
  {
    declare_parameter<double>("horizontal_variance", 0.25);
    declare_parameter<double>("vertical_variance", 1.0);
    declare_parameter<int>("origin_fixes", 25);
    for (const char * name : {"horizontal_variance", "vertical_variance"}) {
      const double v = get_parameter(name).as_double();
      if (!(std::isfinite(v) && v > 0.0)) {
        throw std::invalid_argument(
          std::string("parameter ") + name + " must be a variance above 0, got " +
          std::to_string(v));
      }
    }
    guard_ = std::make_unique<ParameterGuard>(
      *this, std::vector<std::string>{}, std::set<std::string>{}, std::set<std::string>{},
      std::set<std::string>{"horizontal_variance", "vertical_variance", "origin_fixes"});
    horizontal_ = get_parameter("horizontal_variance").as_double();
    vertical_ = get_parameter("vertical_variance").as_double();
    origin_ =
      std::make_unique<OriginAverage>(static_cast<int>(get_parameter("origin_fixes").as_int()));
    pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("gps_relay", 10);
    // best effort: takes a receiver of either reliability
    sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "gps/fix", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::NavSatFix::SharedPtr msg) {on_fix(*msg);});
  }

private:
  void on_fix(sensor_msgs::msg::NavSatFix msg)
  {
    std::array<double, 9> received;
    std::copy(msg.position_covariance.begin(), msg.position_covariance.end(), received.begin());
    const auto [covariance, kind] =
      position_covariance(received, msg.position_covariance_type, horizontal_, vertical_);
    std::copy(covariance.begin(), covariance.end(), msg.position_covariance.begin());
    msg.position_covariance_type = static_cast<uint8_t>(kind);
    if (!origin_->done()) {
      const auto mean = origin_->add(
        msg.latitude, msg.longitude, msg.altitude,
        msg.status.status != sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
      if (!mean) {
        return;
      }
      msg.latitude = (*mean)[0];
      msg.longitude = (*mean)[1];
      msg.altitude = (*mean)[2];
      for (auto & v : msg.position_covariance) {
        v /= origin_->count();
      }
      RCLCPP_INFO(get_logger(), "origin set from the mean of %d fixes", origin_->count());
    }
    pub_->publish(msg);
  }

  double horizontal_, vertical_;
  std::unique_ptr<OriginAverage> origin_;
  std::unique_ptr<ParameterGuard> guard_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_;
};

}  // namespace rover_localization_base

RCLCPP_COMPONENTS_REGISTER_NODE(rover_localization_base::GpsRelayNode)
