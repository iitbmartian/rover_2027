// The adaptive EKF as a node: wheel, IMU and GPS messages in, odometry/filtered and TF out.
#include <array>
#include <chrono>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_aekf/estimator.hpp"
#include "rover_aekf/measurements.hpp"
#include "rover_aekf/sage_husa.hpp"
#include "rover_localization_base/angles.hpp"
#include "rover_localization_base/parameter_guard.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace rover_aekf
{

namespace
{

constexpr std::array<const char *, 4> kWheels = {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"};

double seconds(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

std::vector<std::string> split(const std::string & text)
{
  std::vector<std::string> out;
  std::stringstream stream(text);
  for (std::string item; std::getline(stream, item, ','); ) {
    out.push_back(item);
  }
  return out;
}

}  // namespace

class AekfNode : public rclcpp::Node
{
public:
  explicit AekfNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("aekf_node", options)
  {
    declare_parameter<std::string>("wheel_input", "individual_wheels");
    declare_parameter<bool>("use_imu", false);
    declare_parameter<bool>("use_gps", false);
    declare_parameter<bool>("publish_tf", true);
    declare_parameter<double>("filter.rate", 50.0);  // Hz
    declare_parameter<std::string>("filter.odom_frame", "odom");
    declare_parameter<std::string>("filter.child_frame", "base_footprint");
    declare_parameter<bool>("filter.two_d_mode", true);
    declare_parameter<std::vector<double>>(
      "filter.process_noise_diagonal",
      {0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.1, 0.1, 0.05, 0.05, 0.05, 0.05});  // per second
    declare_parameter<std::vector<double>>(
      "filter.initial_estimate_diagonal", std::vector<double>(12, 1e-9));
    declare_parameter<double>("filter.gate_probability", 0.9999);
    declare_parameter<double>("filter.max_covariance_trace", 1e6);
    declare_parameter<double>("filter.report_period", 0.5);  // s
    declare_parameter<std::string>("sources.wheels.fuse", "vx,vy,vz");
    declare_parameter<double>("sources.wheels.default_variance", 0.01);
    declare_parameter<std::string>("sources.body_yaw.topic", "mobility/wheel_odom");
    declare_parameter<std::string>("sources.body_yaw.fuse", "vyaw");
    declare_parameter<double>("sources.body_yaw.default_variance", 0.01);
    declare_parameter<std::string>("sources.imu.topic", "imu_relay");
    declare_parameter<std::string>("sources.imu.fuse", "roll,pitch,vroll,vpitch,vyaw");
    declare_parameter<double>("sources.imu.default_variance", 0.01);
    declare_parameter<std::string>("sources.gps.topic", "odometry/gps");
    declare_parameter<std::string>("sources.gps.fuse", "x,y");
    declare_parameter<double>("sources.gps.default_variance", 1.0);
    const Adaptation a;
    declare_parameter<double>("adaptation.forgetting", a.forgetting);
    declare_parameter<bool>("adaptation.adapt_r", a.adapt_r);
    declare_parameter<bool>("adaptation.adapt_q", a.adapt_q);
    declare_parameter<bool>("adaptation.diagonal_only", a.diagonal_only);
    declare_parameter<int>("adaptation.warmup_updates", a.warmup_updates);
    declare_parameter<double>("adaptation.max_change_ratio", a.max_change_ratio);
    declare_parameter<double>("adaptation.r_ratio_bound", a.r_ratio_bound);
    declare_parameter<double>("adaptation.r_floor", a.r_floor);
    declare_parameter<double>("adaptation.q_ratio_bound", a.q_ratio_bound);
    declare_parameter<double>("adaptation.q_floor", a.q_floor);
    declare_parameter<double>("adaptation.max_dt", a.max_dt);

    // everything is read at start
    std::set<std::string> fixed;
    for (const auto & name : list_parameters({}, 0).names) {
      if (name != "use_sim_time") {
        fixed.insert(name);
      }
    }
    const std::set<std::string> positive = {
      "filter.rate", "filter.report_period", "filter.max_covariance_trace"};
    guard_ = std::make_unique<rover_localization_base::ParameterGuard>(
      *this, std::vector<std::string>(positive.begin(), positive.end()), std::set<std::string>{},
      positive, fixed);

    estimator_ = build();
    odom_frame_ = get_parameter("filter.odom_frame").as_string();
    child_frame_ = get_parameter("filter.child_frame").as_string();
    pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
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
    if (!odometry_only) {
      for (const char * wheel : kWheels) {
        subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          std::string(wheel) + "/odom_relayed", 10,
            [this, name = std::string(wheel)](nav_msgs::msg::Odometry::SharedPtr m) {
              const auto & t = m->twist;
              use(name, wheel_values({t.twist.linear.x, t.twist.linear.y, t.twist.linear.z},
              t.covariance), m->header.stamp);
          }));
      }
    }
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("sources.body_yaw.topic").as_string(), 10,
        [this, odometry_only](nav_msgs::msg::Odometry::SharedPtr m) {
          const auto & t = m->twist;
          use("body_yaw",
          odometry_only ?
          odometry_values(t.twist.linear.x, t.twist.linear.y, t.twist.angular.z, t.covariance) :
          body_values(t.twist.angular.z, t.covariance),
          m->header.stamp);
      }));
    if (get_parameter("use_imu").as_bool()) {
      subs_.push_back(create_subscription<sensor_msgs::msg::Imu>(
        get_parameter("sources.imu.topic").as_string(), 10,
          [this](sensor_msgs::msg::Imu::SharedPtr m) {on_imu(*m);}));
    }
    if (get_parameter("use_gps").as_bool()) {
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
        get_parameter("sources.gps.topic").as_string(), 10,
          [this](nav_msgs::msg::Odometry::SharedPtr m) {
            const auto & p = m->pose;
            use("gps", gps_values({p.pose.position.x, p.pose.position.y, p.pose.position.z},
            p.covariance), m->header.stamp);
        }));
    }
    timers_.push_back(rclcpp::create_timer(
      this, get_clock(),
        rclcpp::Duration::from_seconds(1.0 / get_parameter("filter.rate").as_double()),
        [this] {publish();}));
    timers_.push_back(rclcpp::create_timer(
      this, get_clock(),
      rclcpp::Duration::from_seconds(get_parameter("filter.report_period").as_double()),
        [this] {report();}));
  }

private:
  std::unique_ptr<Estimator> build()
  {
    auto source = [this](const std::string & name) {
        return SourceSpec{
        split(get_parameter("sources." + name + ".fuse").as_string()),
        get_parameter("sources." + name + ".default_variance").as_double()};
      };
    const bool imu = get_parameter("use_imu").as_bool();
    const bool gps = get_parameter("use_gps").as_bool();
    Adaptation a;
    a.forgetting = get_parameter("adaptation.forgetting").as_double();
    a.adapt_r = get_parameter("adaptation.adapt_r").as_bool();
    a.adapt_q = get_parameter("adaptation.adapt_q").as_bool();
    a.diagonal_only = get_parameter("adaptation.diagonal_only").as_bool();
    a.warmup_updates = static_cast<int>(get_parameter("adaptation.warmup_updates").as_int());
    a.max_change_ratio = get_parameter("adaptation.max_change_ratio").as_double();
    a.r_ratio_bound = get_parameter("adaptation.r_ratio_bound").as_double();
    a.r_floor = get_parameter("adaptation.r_floor").as_double();
    a.q_ratio_bound = get_parameter("adaptation.q_ratio_bound").as_double();
    a.q_floor = get_parameter("adaptation.q_floor").as_double();
    a.max_dt = get_parameter("adaptation.max_dt").as_double();
    return std::make_unique<Estimator>(
      build_sources(
        source("wheels"), source("body_yaw"), imu ? std::optional(source("imu")) : std::nullopt,
        gps ? std::optional(source("gps")) : std::nullopt),
      std::make_shared<SageHusa>(a),
        get_parameter("filter.process_noise_diagonal").as_double_array(),
      get_parameter("filter.initial_estimate_diagonal").as_double_array(),
      get_parameter("filter.two_d_mode").as_bool(),
      get_parameter("filter.gate_probability").as_double(),
      get_parameter("filter.max_covariance_trace").as_double());
  }

  void use(
    const std::string & name, const Values & values,
    const builtin_interfaces::msg::Time & stamp)
  {
    const auto & sources = estimator_->sources();
    for (const auto & source : sources) {
      if (source.name == name) {
        const auto picked = pick(source, values);
        if (picked) {
          estimator_->process(name, picked->first, picked->second, seconds(stamp));
        }
        return;
      }
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    const auto & o = msg.orientation;
    const auto & w = msg.angular_velocity;
    std::array<double, 9> oc, wc;
    std::copy(msg.orientation_covariance.begin(), msg.orientation_covariance.end(), oc.begin());
    std::copy(msg.angular_velocity_covariance.begin(), msg.angular_velocity_covariance.end(),
      wc.begin());
    const auto values = imu_values({o.x, o.y, o.z, o.w}, oc, {w.x, w.y, w.z}, wc);
    for (const char * name : {"imu_orientation", "imu_rates"}) {
      if (estimator_->has_source(name)) {
        use(name, values, msg.header.stamp);
      }
    }
  }

  void publish()
  {
    const auto stamp = get_clock()->now();
    const auto [x, covariance] = estimator_->state_at(stamp.nanoseconds() * 1e-9);
    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = child_frame_;
    auto & pose = out.pose.pose;
    auto & twist = out.twist.twist;
    pose.position.x = x(0);
    pose.position.y = x(1);
    pose.position.z = x(2);
    const auto q = rover_localization_base::quaternion_from_rpy(x(3), x(4), x(5));
    pose.orientation.x = q[0];
    pose.orientation.y = q[1];
    pose.orientation.z = q[2];
    pose.orientation.w = q[3];
    twist.linear.x = x(6);
    twist.linear.y = x(7);
    twist.linear.z = x(8);
    twist.angular.x = x(9);
    twist.angular.y = x(10);
    twist.angular.z = x(11);
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {
        out.pose.covariance[6 * i + j] = covariance(i, j);
        out.twist.covariance[6 * i + j] = covariance(6 + i, 6 + j);
      }
    }
    pub_->publish(out);
    if (tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header = out.header;
      t.child_frame_id = child_frame_;
      t.transform.translation.x = pose.position.x;
      t.transform.translation.y = pose.position.y;
      t.transform.translation.z = pose.position.z;
      t.transform.rotation = pose.orientation;
      tf_->sendTransform(t);
    }
  }

  void report()
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = std::string(get_name()) + ": adaptation";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "running";
    for (const auto & [key, value] : estimator_->report()) {
      if (key == "covariance_resets" && value != "0") {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "the covariance had to be reset";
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

  std::unique_ptr<Estimator> estimator_;
  std::unique_ptr<rover_localization_base::ParameterGuard> guard_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::string odom_frame_, child_frame_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

}  // namespace rover_aekf

RCLCPP_COMPONENTS_REGISTER_NODE(rover_aekf::AekfNode)
