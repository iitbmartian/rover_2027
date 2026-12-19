// The histogram filter as a node: wheel, IMU and GPS messages in, odometry/filtered and TF out.
#include <array>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_histogram_filter/estimator.hpp"
#include "rover_localization_base/angles.hpp"
#include "rover_localization_base/parameter_guard.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace rover_histogram_filter
{

namespace
{

constexpr std::array<const char *, 4> kWheels = {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"};
constexpr double kNoOrientation = -1.0;  // first covariance element of an IMU without orientation

double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

}  // namespace

class HistogramFilterNode : public rclcpp::Node
{
public:
  explicit HistogramFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("histogram_filter_node", options)
  {
    declare_parameter<std::string>("wheel_input", "individual_wheels");
    declare_parameter<bool>("use_imu", false);
    declare_parameter<bool>("use_gps", false);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<double>("filter.rate", 20.0);  // Hz
    declare_parameter<std::string>("filter.odom_frame", "odom");
    declare_parameter<std::string>("filter.child_frame", "base_footprint");
    declare_parameter<double>("filter.report_period", 0.5);  // s
    // the belief as an OccupancyGrid, for RViz
    declare_parameter<bool>("filter.publish_grid", false);
    declare_parameter<double>("filter.grid_period", 1.0);  // s between the debug grids
    const GridSettings g;
    declare_parameter<double>("grid.resolution", g.resolution);
    declare_parameter<double>("grid.half_size", g.half_size);
    declare_parameter<int>("grid.yaw_bins", g.yaw_bins);
    declare_parameter<double>("grid.position_noise", g.position_noise);
    declare_parameter<double>("grid.yaw_noise", g.yaw_noise);
    declare_parameter<double>("grid.start_position_sigma", g.start_position_sigma);
    declare_parameter<double>("grid.start_yaw_sigma", g.start_yaw_sigma);
    declare_parameter<double>("grid.recenter_fraction", g.recenter_fraction);
    declare_parameter<double>("grid.reset_sigma", g.reset_sigma);
    declare_parameter<double>("grid.likelihood_floor", g.likelihood_floor);
    declare_parameter<double>("velocity.sensor_timeout", 0.5);  // s
    declare_parameter<double>("velocity.variance_floor", 1e-4);  // (m/s)^2
    declare_parameter<double>("velocity.smoothing_time", 0.5);  // s
    declare_parameter<double>("velocity.max_dt", 0.5);  // s
    declare_parameter<double>("sources.wheels.default_variance", 0.01);
    declare_parameter<std::string>("sources.body_yaw.topic", "mobility/wheel_odom");
    declare_parameter<double>("sources.body_yaw.default_variance", 0.01);
    declare_parameter<std::string>("sources.imu.topic", "imu_relay");
    declare_parameter<double>("sources.imu.default_variance", 0.01);
    declare_parameter<bool>("sources.imu.yaw_absolute", false);
    declare_parameter<double>("sources.imu.yaw_variance", 0.05);
    declare_parameter<std::string>("sources.gps.topic", "odometry/gps");
    declare_parameter<double>("sources.gps.default_variance", 1.0);

    // everything is read at start
    std::set<std::string> fixed;
    for (const auto & name : list_parameters({}, 0).names) {
      if (name != "use_sim_time") {
        fixed.insert(name);
      }
    }
    const std::set<std::string> positive = {
      "filter.rate", "filter.report_period", "filter.grid_period", "grid.resolution",
      "grid.half_size", "velocity.sensor_timeout", "velocity.max_dt"};
    guard_ = std::make_unique<rover_localization_base::ParameterGuard>(
      *this, std::vector<std::string>(positive.begin(), positive.end()), std::set<std::string>{},
      positive, fixed);

    GridSettings grid;
    grid.resolution = get_parameter("grid.resolution").as_double();
    grid.half_size = get_parameter("grid.half_size").as_double();
    grid.yaw_bins = static_cast<int>(get_parameter("grid.yaw_bins").as_int());
    grid.position_noise = get_parameter("grid.position_noise").as_double();
    grid.yaw_noise = get_parameter("grid.yaw_noise").as_double();
    grid.start_position_sigma = get_parameter("grid.start_position_sigma").as_double();
    grid.start_yaw_sigma = get_parameter("grid.start_yaw_sigma").as_double();
    grid.recenter_fraction = get_parameter("grid.recenter_fraction").as_double();
    grid.reset_sigma = get_parameter("grid.reset_sigma").as_double();
    grid.likelihood_floor = get_parameter("grid.likelihood_floor").as_double();
    localizer_ = std::make_unique<Localizer>(
      HistogramFilter(grid),
      VelocityFusion(
        get_parameter("velocity.sensor_timeout").as_double(),
        get_parameter("velocity.variance_floor").as_double(),
        get_parameter("velocity.smoothing_time").as_double()),
      get_parameter("velocity.max_dt").as_double(),
      get_parameter("use_imu").as_bool() && get_parameter("sources.imu.yaw_absolute").as_bool(),
      get_parameter("sources.imu.yaw_variance").as_double());
    odom_frame_ = get_parameter("filter.odom_frame").as_string();
    child_frame_ = get_parameter("filter.child_frame").as_string();
    resolution_ = grid.resolution;

    pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    if (get_parameter("filter.publish_grid").as_bool()) {
      grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("histogram_filter/belief", 1);
    }
    if (get_parameter("publish_tf").as_bool()) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }
    // individual_wheels: each wheel's velocity and the yaw rate of the drive stack's wheel
    // odometry. wheel_odometry: that odometry alone, as vx, vy and the yaw rate.
    const auto wheel_input = get_parameter("wheel_input").as_string();
    if (wheel_input != "individual_wheels" && wheel_input != "wheel_odometry") {
      throw std::invalid_argument(
        "parameter wheel_input must be individual_wheels or wheel_odometry, got " + wheel_input);
    }
    const bool odometry_only = wheel_input == "wheel_odometry";
    const double wheels_default = get_parameter("sources.wheels.default_variance").as_double();
    if (!odometry_only) {
      for (const char * wheel : kWheels) {
        subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          std::string(wheel) + "/odom_relayed", 10,
            [this, name = std::string(wheel),
            wheels_default](nav_msgs::msg::Odometry::SharedPtr m) {
              const auto & c = m->twist.covariance;
              localizer_->velocity(
              name, seconds(m->header.stamp),
                {{"vx", {m->twist.twist.linear.x, c[0]}}, {"vy", {m->twist.twist.linear.y, c[7]}}},
              wheels_default);
          }));
      }
    }
    const double body_default = get_parameter("sources.body_yaw.default_variance").as_double();
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("sources.body_yaw.topic").as_string(), 10,
        [this, body_default, odometry_only](nav_msgs::msg::Odometry::SharedPtr m) {
          const auto & t = m->twist;
          AxisValues values = {
            {"vyaw", {t.twist.angular.z, t.covariance[35]}}};
          if (odometry_only) {
            values["vx"] = {t.twist.linear.x, t.covariance[0]};
            values["vy"] = {t.twist.linear.y, t.covariance[7]};
          }
          localizer_->velocity("body_yaw", seconds(m->header.stamp), values, body_default);
      }));
    if (get_parameter("use_imu").as_bool()) {
      imu_default_ = get_parameter("sources.imu.default_variance").as_double();
      subs_.push_back(create_subscription<sensor_msgs::msg::Imu>(
        get_parameter("sources.imu.topic").as_string(), 10,
          [this](sensor_msgs::msg::Imu::SharedPtr m) {on_imu(*m);}));
    }
    if (get_parameter("use_gps").as_bool()) {
      gps_default_ = get_parameter("sources.gps.default_variance").as_double();
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
        get_parameter("sources.gps.topic").as_string(), 10,
          [this](nav_msgs::msg::Odometry::SharedPtr m) {
            const auto & p = m->pose;
            localizer_->gps(
            seconds(m->header.stamp), p.pose.position.x, p.pose.position.y, p.covariance[0],
            p.covariance[7], gps_default_);
        }));
    }
    auto every = [this](double period, std::function<void()> f) {
        timers_.push_back(rclcpp::create_timer(
          this, get_clock(), rclcpp::Duration::from_seconds(period), std::move(f)));
      };
    every(1.0 / get_parameter("filter.rate").as_double(), [this] {step();});
    every(get_parameter("filter.report_period").as_double(), [this] {report();});
    if (grid_pub_) {
      every(get_parameter("filter.grid_period").as_double(), [this] {publish_grid();});
    }
  }

private:
  double now() {return get_clock()->now().nanoseconds() * 1e-9;}

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    const double stamp = seconds(msg.header.stamp);
    localizer_->velocity(
      "imu", stamp, {{"vyaw", {msg.angular_velocity.z, msg.angular_velocity_covariance[8]}}},
      imu_default_);
    if (msg.orientation_covariance[0] != kNoOrientation) {
      const auto & o = msg.orientation;
      const auto rpy = rover_localization_base::rpy_from_quaternion(o.x, o.y, o.z, o.w);
      localizer_->attitude(rpy.roll, rpy.pitch, rpy.yaw, msg.orientation_covariance[8], stamp);
    }
  }

  void step()
  {
    localizer_->step(now());
    publish();
  }

  void publish()
  {
    const auto stamp = get_clock()->now();
    const State s = localizer_->state();
    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = child_frame_;
    auto & pose = out.pose.pose;
    pose.position.x = s.x;
    pose.position.y = s.y;
    const auto q = rover_localization_base::quaternion_from_rpy(s.roll, s.pitch, s.yaw);
    pose.orientation.x = q[0];
    pose.orientation.y = q[1];
    pose.orientation.z = q[2];
    pose.orientation.w = q[3];
    out.twist.twist.linear.x = s.vx;
    out.twist.twist.linear.y = s.vy;
    out.twist.twist.angular.z = s.vyaw;
    for (int i = 0; i < 6; ++i) {
      out.pose.covariance[7 * i] = kTiny;
      out.twist.covariance[7 * i] = kTiny;
    }
    const std::array<int, 3> index = {0, 1, 5};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        out.pose.covariance[6 * index[a] + index[b]] = s.pose_covariance(a, b);
      }
    }
    out.twist.covariance[0] = out.twist.covariance[7] = s.velocity_variance_xy;
    out.twist.covariance[35] = s.velocity_variance_yaw;
    pub_->publish(out);
    if (tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header = out.header;
      t.child_frame_id = child_frame_;
      t.transform.translation.x = s.x;
      t.transform.translation.y = s.y;
      t.transform.rotation = pose.orientation;
      tf_->sendTransform(t);
    }
  }

  void publish_grid()
  {
    const auto belief = localizer_->grid.marginal();
    const int n = localizer_->grid.cells();
    const double peak = std::max(*std::max_element(belief.begin(), belief.end()), 1e-300);
    nav_msgs::msg::OccupancyGrid out;
    out.header.stamp = get_clock()->now();
    out.header.frame_id = odom_frame_;
    out.info.resolution = resolution_;
    out.info.width = out.info.height = n;
    out.info.origin.position.x = localizer_->grid.origin_x() - resolution_ / 2;
    out.info.origin.position.y = localizer_->grid.origin_y() - resolution_ / 2;
    out.info.origin.orientation.w = 1.0;
    out.data.resize(belief.size());
    for (size_t i = 0; i < belief.size(); ++i) {
      out.data[i] = static_cast<int8_t>(std::nearbyint(100.0 * belief[i] / peak));
    }
    grid_pub_->publish(out);
  }

  void report()
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = std::string(get_name()) + ": belief";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message =
      localizer_->dead_reckoning() ? "dead reckoning, nothing corrects the position" :
      "running";
    for (const auto & [key, value] : localizer_->report(now())) {
      if (key == "resets" && value != "0") {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "the belief had to be reset";
      }
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    }
    diagnostic_msgs::msg::DiagnosticArray out;
    out.status.push_back(status);
    out.header.stamp = get_clock()->now();
    diagnostics_->publish(out);
  }

  std::unique_ptr<Localizer> localizer_;
  std::unique_ptr<rover_localization_base::ParameterGuard> guard_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::string odom_frame_, child_frame_;
  double resolution_ = 0.1, imu_default_ = 0.01, gps_default_ = 1.0;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

}  // namespace rover_histogram_filter

RCLCPP_COMPONENTS_REGISTER_NODE(rover_histogram_filter::HistogramFilterNode)
