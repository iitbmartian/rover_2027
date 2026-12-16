// The CAN values of a board node, read from its parameters. No value is written here as a fallback:
// frame types, lengths, offsets, scales, ids and board names come from configs/can through
// rover_configs, which writes one parameter file for each node. A value that is missing stops the
// node with a message that names the parameter. The reader is RequiredParams of rover_actuators,
// the same class the actuator nodes use.
#pragma once

#include "rover_actuators/shared/required_params.hpp"
#include "rover_can_bus/codec/codec.hpp"

namespace rover_sensors
{

namespace codec = rover_can_bus::codec;

using rover_actuators::RequiredParams;

}  // namespace rover_sensors
