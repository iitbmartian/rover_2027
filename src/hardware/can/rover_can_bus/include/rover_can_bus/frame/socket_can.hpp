// Opens the Bus on a Linux SocketCAN raw socket. No ROS.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "rover_can_bus/frame/bus.hpp"

namespace rover_can_bus
{

// The kernel receive stamp, or the realtime clock now when the frame came without one (0).
int64_t stamp_or_now(int64_t kernel_ns);

// Opens the interface of the options.
//
// Example:
//   SocketOptions options;
//   options.channel = channel;  // from buses.yaml
//   std::string why;
//   std::unique_ptr<Bus> bus = open_socket_can(options, why);
//   if (!bus) {warn(why);}
//
// Returns nullptr when the interface cannot be opened, why says what failed.
std::unique_ptr<Bus> open_socket_can(const SocketOptions & options, std::string & why);

}  // namespace rover_can_bus
