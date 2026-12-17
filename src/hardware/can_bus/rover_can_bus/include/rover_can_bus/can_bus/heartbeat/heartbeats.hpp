// The heartbeat frames of the boards: which are due, and which boards are asked at all. No ROS.
// A bad value throws std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/codec/heartbeat_source.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// One board's heartbeat: a frame of two numbers, which the board answers with their sum.
struct HeartbeatSpec
{
  uint8_t node_id = 0;
  uint8_t type = 0;           // of the heartbeat frame
  uint8_t length = 0;         // bytes of it
  codec::Field first;         // where the first number is
  codec::Field second;
  double period = 0.0;        // s between heartbeats
  int64_t value_max = 0;      // the numbers are drawn from 0 to this
  int64_t while_type = -1;    // -1: always. Otherwise only while a frame of this type is heard
  double while_timeout = 0.0;  // s: heard no longer ago than this
  uint32_t seed = 0;          // of the numbers
};

// Example: one board that is asked every 0.1 s while its type 2 frames arrive:
//   Heartbeats beats({spec}, 5);
//   beats.heard(node, 2, now_ns);       // the receive thread
//   for (const Frame & frame : beats.due(now_ns)) {driver.send(frame, Kind::kCommand);}
class Heartbeats
{
public:
  Heartbeats(const std::vector<HeartbeatSpec> & specs, int id_shift);

  // The heartbeats whose period has passed, one per board, each with new numbers. A board that
  // is asked only while it streams is skipped while it does not. Call from one thread.
  std::vector<Frame> due(int64_t now_ns);

  // The period of this board's heartbeat, from the next one on. Throws std::invalid_argument for
  // a period that is not above 0, and when no heartbeat is set for the node. Thread safe.
  void set_period(uint8_t node_id, double seconds);

  // The largest of the numbers drawn for this board. Throws std::invalid_argument when it is not
  // 0 to 2147483647 or does not fit the two fields. Thread safe.
  void set_value_max(uint8_t node_id, int64_t value_max);

  // A frame of this type came from the node. Cheap and safe to call from the receive thread.
  void heard(uint8_t node_id, uint8_t type, int64_t now_ns);

  bool empty() const {return boards_.empty();}

private:
  struct Board
  {
    HeartbeatSpec spec;
    codec::Message message;
    codec::HeartbeatSource source;
    std::atomic<int64_t> period_ns;
    int64_t timeout_ns;
    int64_t next_ns = 0;               // the first one is due at once
    std::atomic<int64_t> heard_ns{0};  // newest frame of while_type, written by the receive thread
    std::atomic<bool> heard_any{false};
    Board(const HeartbeatSpec & spec, codec::Message message, int64_t period, int64_t timeout)
    : spec(spec), message(std::move(message)),
      source(static_cast<int>(spec.value_max), spec.seed), period_ns(period), timeout_ns(timeout) {}
  };

  Board & board_of(uint8_t node_id, const char * parameter);

  int id_shift_;
  // due() and set_value_max(): the source and the message. Behind a pointer so that Heartbeats
  // can still be moved.
  std::unique_ptr<std::mutex> mutex_ = std::make_unique<std::mutex>();
  std::vector<std::unique_ptr<Board>> boards_;  // fixed after construction
  std::vector<Board *> by_node_;                // 256 entries, nullptr: no heartbeat
};

}  // namespace rover_can_bus
