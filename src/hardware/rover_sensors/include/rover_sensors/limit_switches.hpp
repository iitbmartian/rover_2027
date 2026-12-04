// The two limit switches of a board, as directions.yaml says to read them.
#pragma once

#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_sensors
{

struct LimitSwitches
{
  bool swap = false;           // the left and right switch are plugged the other way round
  bool pressed_is_one = true;  // false: a pressed switch reads 0

  // [left, right], 1: pressed, from the two values of the board's frame.
  std_msgs::msg::Int8MultiArray read(double first, double second) const
  {
    std_msgs::msg::Int8MultiArray out;
    out.data = {
      static_cast<int8_t>((first != 0) == pressed_is_one),
      static_cast<int8_t>((second != 0) == pressed_is_one)};
    if (swap) {
      std::swap(out.data[0], out.data[1]);
    }
    return out;
  }
};

// <prefix>swap_limit_switches and <prefix>limit_pressed_is_one.
inline LimitSwitches limit_switches_param(rclcpp::Node & node, const std::string & prefix = "")
{
  LimitSwitches switches;
  switches.swap = node.declare_parameter<bool>(prefix + "swap_limit_switches", false);
  switches.pressed_is_one = node.declare_parameter<bool>(prefix + "limit_pressed_is_one", true);
  return switches;
}

}  // namespace rover_sensors
