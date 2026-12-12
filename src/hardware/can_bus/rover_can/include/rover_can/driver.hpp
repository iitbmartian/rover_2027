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

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rover_can/bus.hpp"
#include "rover_can/tx_queue.hpp"
#include "rover_can/watchdog.hpp"

namespace rover_can
{

struct DriverOptions
{
  int64_t command_timeout_ns = 200000000;
  int64_t reconnect_ns = 500000000;
  std::size_t event_queue = 256;
  std::size_t rx_batch = 64;
  bool rx_timing = true;  // time the receive thread (steady_clock reads only), see DriverStats::rx
  int rx_priority = 0;  // SCHED_FIFO priority, 0: normal. Without permission a warning, no failure
  int tx_priority = 0;
  std::vector<int> rx_cpus;  // the thread pins itself to these at start, empty: not pinned
  std::vector<int> tx_cpus;
  int id_shift = 5;  // a stop drops what waits for its board: node = id >> id_shift
  // A board heard again after this long a silence has restarted: what waits for it is dropped.
  // 0: off
  int64_t board_silent_ns = 0;
  // sending the key id makes the watchdog forget these ids, e.g. a change of control mode
  std::map<uint16_t, std::vector<uint16_t>> cancels;
};

// What the receive thread measured (all zero when rx_timing is off). Times in microseconds. The
// percentiles are the top of a power-of-two bucket of nanoseconds: at most twice too high.
struct RxTiming
{
  double on_frame_us_p50 = 0;
  double on_frame_us_p99 = 0;
  double on_frame_us_p999 = 0;
  double on_frame_us_max = 0;   // time in on_frame per frame
  double gap_us_p99 = 0;
  double gap_us_max = 0;        // from the end of one receive() to the start of the next
  uint64_t backlog_max = 0;     // most frames waiting when the thread came back to read
  uint64_t batches = 0;         // receive() calls that returned frames
  uint64_t batch_full = 0;      // of those, how many hit rx_batch
  uint64_t batch_p50 = 0;
  uint64_t batch_p99 = 0;
};

struct DriverStats
{
  uint64_t received = 0;
  uint64_t sent = 0;
  uint64_t send_failed = 0;    // given up after retries
  uint64_t events_refused = 0;  // event queue full or bus lost
  uint64_t replaced = 0;       // commands a newer one of the same board and type took the place of
  uint64_t reconnects = 0;
  uint64_t kernel_dropped = 0;
  uint64_t error_frames = 0;
  uint64_t callback_errors = 0;  // exceptions out of on_frame
  uint64_t refused_stopped = 0;  // send() for a stopped board
  uint64_t ignored_stopped = 0;  // received from a stopped board, not handed to on_frame
  RxTiming rx;
  std::vector<int> rx_cpus;  // where the threads are pinned, empty: not pinned or refused
  std::vector<int> tx_cpus;
  bool connected = false;
  bool bus_off = false;
};

class Driver
{
public:
  using BusFactory = std::function<std::unique_ptr<Bus>(std::string & why)>;
  using FrameCallback = std::function<void(const Frame &)>;
  using LogCallback = std::function<void(const std::string &)>;  // warnings, called from any thread

  Driver(
    DriverOptions options, std::vector<SafeRule> safe_rules, BusFactory factory,
    FrameCallback on_frame, LogCallback warn);
  ~Driver();  // calls stop()

  void start();
  void stop();

  // kCommand and kStop feed the watchdog of that id; false when the frame was refused (event queue
  // full or bus lost, the board is stopped, or the driver is not running).
  bool send(const Frame & frame, Kind kind);

  // Stops (false) or starts (true) one board, see above. Doing it twice changes nothing. Before
  // start() it only records the choice: nothing at all is then sent to a stopped board.
  void set_board(uint8_t node, bool enable);
  bool board_enabled(uint8_t node) const;

  DriverStats stats() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// SCHED_FIFO for the calling thread. False if not allowed.
bool set_realtime_priority(int priority);

}  // namespace rover_can
