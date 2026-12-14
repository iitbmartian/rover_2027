// Runs the bus: one thread receives, one sends. No ROS.
//
// The receive thread only reads and hands each frame to on_frame, so on_frame must be quick. The
// send thread takes frames in the order of TxQueue and adds the safe frames of silent commands. A
// lost bus is reopened every reconnect period; safe frames are sent first, then the newest command
// of each id that is younger than command_timeout (older ones are forgotten). Events are one-off:
// those waiting when the bus is lost are dropped and new ones are refused until it is back, while
// stop frames are kept. A safe frame that could not be sent is retried until it is sent or a newer
// command of its id arrives. stop() sends every safe frame before the threads end.
//
// Latest command wins: each id (a board and a frame type) has one waiting command, a newer one
// takes its place and is counted in DriverStats::replaced. A board that was silent for
// board_silent_ns and is heard again has restarted: what waited for it is dropped, only commands
// given after that are sent.
//
// A board (node = id >> id_shift) can be stopped and started while the others run. Stopping drops
// what waits for it, then sends its safe frames once, as stop() would; stops already accepted still
// go out. From then on nothing is sent to it and its frames are not handed to on_frame. Starting
// lets it through again with its commands forgotten: the safe frames of at_start rules are sent
// first. The choice holds over stop() and start(). Each thread checks it with one atomic read per
// frame.
#pragma once

#include <memory>
#include <vector>

#include "rover_can_bus/can_bus/driver/driver_events.hpp"
#include "rover_can_bus/can_bus/driver/driver_options.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/queue/command_watchdog.hpp"
#include "rover_can_bus/can_bus/queue/tx_queue.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// The driver of one bus: it composes BusLink, Receiver, Sender, BoardGate and BoardRestarts (a file
// each in this folder) behind this small interface.
//
// Example:
//   Driver driver(
//     options, map.safe_rules(),
//     [socket](std::string & why) {return open_socket_can(socket, why);},
//     [](const Frame & frame) {publish(frame);}, [](const std::string & text) {warn(text);});
//   driver.start();
//   driver.send(frame, Kind::kCommand);
//   driver.stop();  // the safe frames go out first
class Driver
{
public:
  using BusFactory = OpenBus;
  using FrameCallback = FrameHandler;
  using LogCallback = WarnHandler;  // warnings, called from any thread

  // on_event: what the driver parts report about themselves (bus lost and back, a board stopped or
  // restarted, a safe frame), called from any thread. May be empty.
  Driver(
    DriverOptions options, std::vector<SafeRule> safe_rules, BusFactory factory,
    FrameCallback on_frame, LogCallback warn, EventHandler on_event = nullptr);
  ~Driver();  // calls stop()

  void start();
  void stop();

  // kCommand and kStop feed the watchdog of that id; false when the frame was refused (event queue
  // full or bus lost, the board is stopped, or the driver is not running).
  bool send(const Frame & frame, Kind kind);

  // Takes up the live values of the options (the timeouts, waits, retry times and rx_timing) while
  // the threads run. Thread safe. The other members are read at start and stay as they were.
  void set_live(const DriverOptions & options);

  // Stops (false) or starts (true) one board, see above. Doing it twice changes nothing. Before
  // start() it only records the choice: nothing at all is then sent to a stopped board.
  void set_board(uint8_t node, bool enable);
  bool board_enabled(uint8_t node) const;

  DriverStats stats() const;

  // The counts of one board, for what only the caller sees: refusals of the tx topic check and the
  // heartbeats it takes in.
  BoardCounters & board_counters(uint8_t node);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rover_can_bus
