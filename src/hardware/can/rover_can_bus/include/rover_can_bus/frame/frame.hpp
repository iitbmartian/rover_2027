// One CAN frame and the packing of the 11 bit id. No ROS.
#pragma once

#include <array>
#include <cstdint>

namespace rover_can_bus
{

constexpr std::size_t kMaxData = 8;
constexpr uint16_t kMaxId = 0x7FF;

struct Frame
{
  uint16_t id = 0;
  uint8_t length = 0;
  std::array<uint8_t, kMaxData> data{};
  int64_t stamp_ns = 0;  // received frames: kernel time, ns since the epoch
  // frames to send: goes out even to a stopped board. Set by the driver on stops and on the safe
  // frames that stop a board.
  bool passes_gate = false;
  // frames to send, steady clock ns: when the message arrived at the node, and when the queue took
  // the frame in. 0: not known (heartbeats, safe frames).
  int64_t arrived_ns = 0;
  int64_t queued_ns = 0;
};

// id = node << shift | type
inline uint16_t make_id(uint8_t node, uint8_t type, int shift)
{
  return static_cast<uint16_t>(((node << shift) | (type & ((1 << shift) - 1))) & kMaxId);
}
inline uint8_t id_node(uint16_t id, int shift) {return static_cast<uint8_t>(id >> shift);}
inline uint8_t id_type(uint16_t id, int shift)
{
  return static_cast<uint8_t>(id & ((1 << shift) - 1));
}

}  // namespace rover_can_bus
