// BusWatch and BusWatches: the names and settings the supervisor needs for each bus, as plain data.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

/// One bus of configs/can/buses.yaml with the names of its driver, manager, topics and boards.
/**
 * The node fills it from its parameters; nothing here reads a file.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch watch;
 * watch.bus = "can0";
 * watch.interface = "can0";
 * watch.driver = "can_bus_can0";
 * watch.boards = {"fr", "fl"};
 * EXPECT_EQ(watch.boards.size(), 2u);
 * \endcode
 */
struct BusWatch
{
  std::string bus;
  std::string interface;             ///< the kernel's name of the CAN interface
  std::string driver;                ///< node name
  std::string manager;               ///< node name
  std::vector<std::string> boards;   ///< names, in the order of configs/can/boards.yaml
  std::string health_topic;          ///< CanHealth of the manager, latched
  std::string get_state_service;     ///< lifecycle of the driver
  std::string change_state_service;
  std::string control_service;       ///< CanControl of the manager
  int64_t bitrate = 0;               ///< bit/s the interface should have
  int64_t txqueuelen = 0;            ///< frames
  int64_t restart_ms = 0;            ///< ms the kernel waits before it restarts after bus off
};

/// The BusWatch of every bus, and the ones a comma list names.
/**
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch can0;
 * can0.bus = "can0";
 * can0.boards = {"fr"};
 * rover_can_bus::supervisor::BusWatch can1;
 * can1.bus = "can1";
 * can1.boards = {"wrist"};
 * const rover_can_bus::supervisor::BusWatches watches({can0, can1});
 * EXPECT_EQ(watches.of("can1").front().bus, "can1");
 * EXPECT_EQ(watches.of("").size(), 2u);
 * \endcode
 */
class BusWatches
{
public:
  /// Every bus, in the order of configs/can/buses.yaml.
  explicit BusWatches(std::vector<BusWatch> buses);

  /// The watches of the buses in `wanted`, a comma list; empty: every bus with boards.
  /// \throws std::invalid_argument starting with "buses" for a bus that has no boards.
  std::vector<BusWatch> of(const std::string & wanted) const;

private:
  std::vector<BusWatch> buses_;
};

}  // namespace rover_can_bus::supervisor
