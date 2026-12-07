# C++ node

Example: a speed limiter with a command timeout, written as a component. It was built with `-Wall -Wextra
-Wpedantic` and run on Jazzy, alone and in a container.

```text
include/my_robot/speed_limit/limiter.hpp  plain
src/speed_limit/limiter.cpp               plain
src/speed_limit/speed_limiter_node.cpp    ROS
```

Folder rules, including the CMake glob trap with sub-folders, are in
[code:structure C++](../../../../code/skills/structure/references/cpp.md).

## Logic: `limiter.hpp` and `limiter.cpp`

```cpp
#pragma once
#include <optional>

namespace my_robot
{
struct Settings
{
  double max_speed{1.0};  // m/s
  double timeout{0.3};    // s without a command
};

// The speed rule. Throws std::invalid_argument unless both settings are above 0.
class SpeedLimit
{
public:
  explicit SpeedLimit(const Settings & settings);
  // Speed to send: zero when there is no fresh, finite command.
  double apply(std::optional<double> wanted, double age) const;

private:
  const Settings settings_;
};
}  // namespace my_robot

#include "my_robot/speed_limit/limiter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace my_robot
{
SpeedLimit::SpeedLimit(const Settings & settings)
: settings_(settings)
{
  if (!(settings_.max_speed > 0.0 && settings_.timeout > 0.0)) {
    throw std::invalid_argument("parameters max_speed and timeout must be above 0");
  }
}

double SpeedLimit::apply(std::optional<double> wanted, double age) const
{
  if (!wanted || !std::isfinite(*wanted) || age < 0.0 || age > settings_.timeout) {
    return 0.0;
  }
  return std::clamp(*wanted, -settings_.max_speed, settings_.max_speed);
}
}  // namespace my_robot
```

## Node: `speed_limiter_node.cpp`

```cpp
#include <chrono>
#include <memory>
#include <optional>

#include "my_robot/speed_limit/limiter.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/float64.hpp"

namespace my_robot
{
class SpeedLimiterNode : public rclcpp::Node
{
public:
  explicit SpeedLimiterNode(const rclcpp::NodeOptions & options)
  : Node("speed_limiter", options), limit_(declare_settings())
  {
    pub_ = create_publisher<std_msgs::msg::Float64>("speed", 1);
    sub_ = create_subscription<std_msgs::msg::Float64>(
      "speed_wanted", 1,
      [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        wanted_ = msg->data;
        heard_at_ = now();
      });
    timer_ = create_timer(std::chrono::milliseconds(20), [this]() {step();});
    // runs while publishing still works, in a container too
    stop_handle_ = options.context()->add_pre_shutdown_callback([this]() {stop();});
  }

  ~SpeedLimiterNode() override
  {
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(stop_handle_);
    if (rclcpp::ok(get_node_base_interface()->get_context())) {
      stop();  // unloaded from a running container
    }
  }

private:
  Settings declare_settings()
  {
    rcl_interfaces::msg::ParameterDescriptor start_only;
    start_only.read_only = true;
    Settings settings;
    settings.max_speed = declare_parameter("max_speed", settings.max_speed, start_only);
    settings.timeout = declare_parameter("timeout", settings.timeout, start_only);
    return settings;
  }

  void step()
  {
    const double age = wanted_ ? (now() - heard_at_).seconds() : 0.0;
    send(limit_.apply(wanted_, age));
  }

  void stop()
  {
    timer_->cancel();
    send(0.0);
  }

  void send(double speed)
  {
    std_msgs::msg::Float64 msg;
    msg.data = speed;
    pub_->publish(msg);
  }

  const SpeedLimit limit_;
  std::optional<double> wanted_;
  rclcpp::Time heard_at_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::PreShutdownCallbackHandle stop_handle_;
};
}  // namespace my_robot

RCLCPP_COMPONENTS_REGISTER_NODE(my_robot::SpeedLimiterNode)
```

## CMake

```cmake
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

# plain logic: nodes and tests link it
add_library(${PROJECT_NAME}_logic STATIC src/speed_limit/limiter.cpp)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

add_library(speed_limiter_component SHARED src/speed_limit/speed_limiter_node.cpp)
target_link_libraries(speed_limiter_component PRIVATE
  ${PROJECT_NAME}_logic
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS})
rclcpp_components_register_node(speed_limiter_component
  PLUGIN "my_robot::SpeedLimiterNode"
  EXECUTABLE speed_limiter)

install(TARGETS speed_limiter_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_package()
```

`rclcpp_components_register_node` registers the component and also builds a `speed_limiter` executable, so no
`main` is written. `package.xml` lists `rclcpp`, `rclcpp_components` and `std_msgs`.

## Points

- A node that needs a hand-written `main` keeps it to creating the node object and spinning it.
- The constructor takes `rclcpp::NodeOptions`, which components require. It returns quickly: periodic work goes
  on a timer.
- A component has no `main`, so exit behaviour lives in the class. The pre-shutdown callback publishes before the
  context closes; the destructor covers unloading from a running container.
- The pre-shutdown callback runs on the thread that shuts the context down, beside the executor. Where a command
  sent just after the stop would matter, guard `send` with a mutex and a stopping flag.
- `create_timer` follows the node clock and `use_sim_time`. A watchdog that protects hardware uses
  `create_wall_timer` and a steady clock, which keep running without `/clock`.
- A service call is `async_send_request(request, callback)`.

Test the logic library with `ament_add_gtest` linked to `${PROJECT_NAME}_logic`
([ros2:test](../../test/SKILL.md)).

## Sources

- [ament_cmake user documentation](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html)
- [Writing a composable node](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Writing-a-Composable-Node.html)
- [Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Examples are new;
changed from the original. Checked 2026-12-07 for Jazzy.
