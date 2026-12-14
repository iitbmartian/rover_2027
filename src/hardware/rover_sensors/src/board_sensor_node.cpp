/// \file
/// Plugin rover_sensors::BoardSensorNode, executable board_sensor_node: the sensor node of one CAN
/// board of any class. The launch starts it once per board and names it <board>_sensor, the name of
/// its parameter file in rover_configs.
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_sensors/stm32_blackpill/board_sensor_node.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rover_sensors::BoardSensorNode)
