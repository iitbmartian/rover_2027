// WatchParameters: the buses of the supervisor, read from the parameters of rover_configs.
#pragma once

#include <string>

#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_bus::supervisor
{

/// Reads bus_names and, for each bus, `bus.<name>.<key>` into the BusWatches. Needs rclcpp.
/**
 * A value that is not set throws std::invalid_argument naming the parameter and the file of
 * configs/can that holds it.
 *
 * \code{.cpp}
 * rclcpp::Node node("can_supervisor");
 * rover_can_bus::ParameterReader reader(node);
 * rover_can_bus::supervisor::WatchParameters watches(reader);
 * EXPECT_THROW(watches.read(), std::invalid_argument);  // bus_names is not set
 * \endcode
 */
class WatchParameters
{
public:
  explicit WatchParameters(ParameterReader & reader);

  /// Every bus of `bus_names`, in that order.
  BusWatches read();

private:
  BusWatch read_bus(const std::string & bus);

  ParameterReader & reader_;
};

}  // namespace rover_can_bus::supervisor
