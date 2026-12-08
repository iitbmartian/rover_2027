// What waits to be sent. No ROS. Thread safe.
//
// Stop frames go first, then events (all of them, in order), then commands, where only the newest
// frame of each id is kept, so old commands never pile up. A stop drops the waiting events and
// commands of its board (node = id >> id_shift), so that e.g. a queued enable never follows an
// e-stop.
#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>

#include "rover_can/frame.hpp"

namespace rover_can
{

enum class Kind {kCommand, kEvent, kStop};

class TxQueue
{
public:
  explicit TxQueue(std::size_t event_capacity, int id_shift = 5);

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
  std::size_t clear_events();  // forget waiting events and say how many

private:
  // Entries stay in the map once used, so a steady stream of commands allocates nothing.
  struct Command
  {
    Frame frame;
    bool waiting = false;
    bool safe = false;  // from the watchdog
  };
  void drop_waiting(int board);  // drop_board with mutex_ held
  bool any_command() const;
  bool stop_waiting(const Frame & frame) const;

  std::size_t capacity_;
  int id_shift_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Frame> stops_;
  std::deque<Frame> events_;
  std::map<uint16_t, Command> commands_;  // newest per id
  uint16_t next_command_ = 0;           // round robin, so a busy low id cannot starve the others
  bool closed_ = false;
};

}  // namespace rover_can
