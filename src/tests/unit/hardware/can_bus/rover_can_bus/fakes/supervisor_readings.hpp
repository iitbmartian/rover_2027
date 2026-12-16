// Builders of the readings the supervisor's rules judge, for the unit tests.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace fakes
{

/// A board of one health report: healthy for 10 s, at 50 Hz.
inline rover_can_bus::supervisor::BoardReading board(
  const std::string & name, const std::string & state = "healthy")
{
  rover_can_bus::supervisor::BoardReading reading;
  reading.name = name;
  reading.state = state;
  reading.node_id = 1;
  reading.in_state = 10.0;
  reading.rx_rate = 50.0;
  reading.last_age = 0.01;
  reading.heartbeat_delay = 0.002;
  return reading;
}

/// One CanHealth: connected, bus ok, the driver's diagnostics arriving.
inline rover_can_bus::supervisor::HealthReading health(
  const std::vector<rover_can_bus::supervisor::BoardReading> & boards = {})
{
  rover_can_bus::supervisor::HealthReading reading;
  reading.connected = true;
  reading.bus_state = "ok";
  reading.bus_load = 0.1;
  reading.driver_alive = true;
  reading.driver_status = "ok";
  reading.boards = boards;
  return reading;
}

/// A bus whose driver is active and whose manager answers, expecting these boards.
inline rover_can_bus::supervisor::BusReading bus(
  const std::string & name = "can0", const std::vector<std::string> & boards = {})
{
  rover_can_bus::supervisor::BusReading reading;
  reading.bus = name;
  reading.interface = name;
  reading.driver_state = "active";
  reading.manager = "alive";
  std::vector<rover_can_bus::supervisor::BoardReading> reported;
  for (const std::string & each : boards) {
    reported.push_back(board(each));
  }
  reading.health = health(reported);
  reading.boards = boards;
  return reading;
}

}  // namespace fakes
