// What the supervisor's rules judge: levels, one reading per bus, board and system, and the rows.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/status/values.hpp"

namespace rover_can_bus::supervisor
{

/// How bad something is. The order is from best to worst.
enum class Level {kOk, kWarn, kError};

/// ok, warn or error.
const char * level_name(Level level);

/// The worst of `levels`, kOk when there are none.
Level worst(const std::vector<Level> & levels);

/// One problem a collector or rule found, with the sentence that names it.
struct Finding
{
  Level level = Level::kOk;
  std::string text;
};

/// What one collector found: a level, a sentence for a problem, and values to show.
/**
 * Made by the collectors, see the example of InterfaceCollector.
 */
struct Report
{
  Level level = Level::kOk;
  std::string text;  ///< said in the overall reason when the level is not ok
  Values values;     ///< shown in the status

  /// The worst level of `findings`, their sentences joined with "; ", and `values`.
  static Report of(const std::vector<Finding> & findings, Values values);
};

/// One board of a CanHealth, with what the board collector adds. Made by HealthMessage::reading.
struct BoardReading
{
  std::string name;
  std::string state;              ///< unknown, healthy, unhealthy (heartbeat), lost or stopped
  int64_t node_id = 0;
  std::string reason;
  double in_state = -1.0;         ///< s in this state, -1: not known
  double rx_rate = 0.0;           ///< frames/s
  double last_age = -1.0;         ///< s since the newest frame, -1: none yet
  double heartbeat_delay = -1.0;  ///< s from request to reply, from the board node, -1: none
  int64_t restarts_recent = 0;    ///< restarts the board reported lately
  Level extra_level = Level::kOk;  ///< what the board collector found
  std::string extra_text;
  Values extra_values;
};

/// One CanHealth of a manager. Made by HealthMessage::reading.
struct HealthReading
{
  bool connected = false;
  std::string bus_state;
  double bus_load = 0.0;       ///< 0 to 1
  bool driver_alive = false;   ///< the manager hears the driver's diagnostics
  std::string driver_status;
  uint64_t unknown_ids = 0;
  uint64_t error_frames = 0;
  std::vector<BoardReading> boards;
};

/// One bus at one time: its driver, its manager, its health and what collectors found.
/**
 * Made by BusTracker::reading, see its example.
 */
struct BusReading
{
  std::string bus;
  std::string interface;
  std::string driver_state;  ///< a lifecycle label, or waiting, or no answer
  std::string manager;       ///< alive, silent, waiting or off (not launched)
  std::optional<HealthReading> health;  ///< none without a manager that answers
  std::vector<std::string> boards;      ///< names of the boards on the bus
  std::string note;          ///< what the keeper does with the driver
  std::vector<Report> reports;  ///< of the interface and controller collectors
  std::string driver_node;   ///< node names, for a hint that names the node to look at
  std::string manager_node;
};

/// The machine under the CAN system. Made by PowerCollector::collect.
struct SystemReading
{
  bool under_voltage = false;  ///< now or since boot
  std::vector<Report> reports;  ///< of the power collector
};

/// One status of can/status. Made by CanSummary::rows, see its example.
struct Row
{
  std::string name;
  Level level = Level::kOk;
  std::string message;
  Values values;
  std::string hardware_id;

  bool operator==(const Row & other) const;
};

}  // namespace rover_can_bus::supervisor
