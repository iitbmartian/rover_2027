// Board names in a list: "fr,fl" and back. No ROS.
#pragma once

#include <set>
#include <string>
#include <vector>

namespace rover_can_bus
{

// "fr,fl" or "fr, fl" -> {fl, fr}
//
// Example:
//   const std::set<std::string> stopped = split_names("fr, fl");
std::set<std::string> split_names(const std::string & list);

// {"a", "b"} -> "a,b"
std::string join_names(const std::vector<std::string> & names);

}  // namespace rover_can_bus
