// What the network interface counted before the socket saw a frame. No ROS.
#pragma once

#include <cstdint>
#include <string>

namespace rover_can_bus
{

// Frames the adapter or its driver lost before the socket (rx_over_errors + rx_dropped +
// rx_fifo_errors of /sys/class/net/<channel>/statistics). Zero if not readable.
//
// Example:
//   const uint64_t lost = adapter_lost(channel);
uint64_t adapter_lost(const std::string & channel);

}  // namespace rover_can_bus
