// The parameter of a motor pair frame that only the wrist and the link base have.
#pragma once

#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/arm/motor_pair.hpp"
#include "rover_actuators/shared/frame_params.hpp"

namespace rover_actuators
{

// swap_motors of directions.yaml: the two motors are plugged in the other way round, so each command
// goes into the other motor's bytes. A motor's invert stays with its command.
inline void swap_motors_param(rclcpp::Node & node, MotorPairLayout & layout)
{
  if (node.declare_parameter<bool>("swap_motors", false)) {
    std::swap(layout.first.direction, layout.second.direction);
    std::swap(layout.first.pwm, layout.second.pwm);
  }
}

}  // namespace rover_actuators
