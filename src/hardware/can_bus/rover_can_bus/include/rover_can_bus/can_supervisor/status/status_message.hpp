// Conversions between the ROS messages and the plain readings and rows of the supervisor.
#pragma once

#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"
#include "rover_msgs/msg/can_health.hpp"

namespace rover_can_bus::supervisor
{

/// A CanHealth as a HealthReading. Holds no state.
/**
 * \code{.cpp}
 * rover_msgs::msg::CanHealth message;
 * message.connected = true;
 * message.bus_state = "ok";
 * const auto reading = rover_can_bus::supervisor::HealthMessage::reading(message, 12.0);
 * EXPECT_TRUE(reading.connected);
 * EXPECT_TRUE(reading.boards.empty());
 * \endcode
 */
class HealthMessage
{
public:
  /// The HealthReading of `message`; `now_seconds` (node clock) gives each board's time in its
  /// state, -1 when the board gives no time.
  static HealthReading reading(const rover_msgs::msg::CanHealth & message, double now_seconds);
};

/// The rows of a DiagnosticArray published from StatusArray. Holds no state.
/**
 * See the example of StatusArray.
 */
class StatusRows
{
public:
  /// One Row per status, its values as text; a level other than OK, WARN or ERROR is an error.
  static std::vector<Row> of(const diagnostic_msgs::msg::DiagnosticArray & array);
};

/// The status rows as a DiagnosticArray. Holds no state.
/**
 * \code{.cpp}
 * using rover_can_bus::supervisor::Level;
 * const std::vector<rover_can_bus::supervisor::Row> rows{
 *   {"can_supervisor: overall", Level::kOk, "all ok", {{"buses", "1"}}, ""}};
 * const auto array = rover_can_bus::supervisor::StatusArray::of(rows, builtin_interfaces::msg::Time());
 * EXPECT_EQ(rover_can_bus::supervisor::StatusRows::of(array), rows);
 * \endcode
 */
class StatusArray
{
public:
  /// The DiagnosticArray of `rows`, stamped with `stamp`.
  static diagnostic_msgs::msg::DiagnosticArray of(
    const std::vector<Row> & rows, const builtin_interfaces::msg::Time & stamp);
};

}  // namespace rover_can_bus::supervisor
