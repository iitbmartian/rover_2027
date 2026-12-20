// What waits to be sent. No ROS. Thread safe.
//
// Stop frames go first, then events (all of them, in order), then commands, where each id (a board
// and a frame type) has one waiting slot: the newest command takes it, so old commands never pile
// up and the latest always wins. Each command that a newer one took the place of is counted in
// replaced(). A stop drops the waiting events and commands of its board (node = id >> id_shift), so
// that e.g. a queued enable never follows a stop frame.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <vector>

#include "rover_can_bus/board_rules/send_rules.hpp"
#include "rover_can_bus/can_bus/driver/board_counters.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

class TxQueue
{
public:
  // counts: where the commands that are replaced are counted for their board, may be null.
  explicit TxQueue(std::size_t event_capacity, int id_shift, BoardCounterTable * counts = nullptr);

  // False when the event queue is full: the frame is not taken, the caller must report it.
  bool push(const Frame & frame, Kind kind);

  // The watchdog's safe frame, queued as a command that drop_safe can take back.
  void push_safe(const Frame & frame);
  void drop_safe(uint16_t id);  // a real command of this id stays

  // A stop that was popped but could not be sent: first in line again, drops nothing.
  void requeue_stop(const Frame & frame);

  // The next frame to send, and its kind. False after the timeout, or once closed and empty.
  bool pop(Frame & frame, std::chrono::nanoseconds timeout, Kind * kind = nullptr);

  bool has_stop();  // so a sender retrying another frame can let a stop pass

  void drop_board(int board);  // forget its waiting commands and events, stops stay

  void close();           // wakes pop, frames still waiting can be taken
  void clear_commands();  // forget waiting commands, after the bus was lost

  // After the bus was lost: forgets the waiting safe frames and every waiting command taken in
  // before `limit_ns` (steady clock, ns since its epoch). Gives the ids of the commands it keeps,
  // the newest of each id.
  std::vector<uint16_t> keep_commands_since(int64_t limit_ns);

  // Commands that a newer command of the same id replaced before they were sent. Safe frames and
  // stops are not counted.
  uint64_t replaced();
  std::size_t clear_events();  // forget waiting events and say how many

private:
  // Entries stay in the map once used, so a steady stream of commands allocates nothing.
  struct Command
  {
    Frame frame;
    bool waiting = false;
    bool safe = false;  // from the watchdog
    int64_t stamp_ns = 0;  // steady clock, when it was taken in
  };
  void drop_waiting(int board);  // drop_board with mutex_ held
  bool any_command() const;
  bool stop_waiting(const Frame & frame) const;

  std::size_t capacity_;
  int id_shift_;
  BoardCounterTable * counts_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Frame> stops_;
  std::deque<Frame> events_;
  std::map<uint16_t, Command> commands_;  // newest per id
  uint16_t next_command_ = 0;           // round robin, so a busy low id cannot starve the others
  uint64_t replaced_ = 0;
  bool closed_ = false;
};

}  // namespace rover_can_bus
