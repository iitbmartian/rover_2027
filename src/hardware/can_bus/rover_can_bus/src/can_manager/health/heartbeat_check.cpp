#include "rover_can_bus/can_manager/health/heartbeat_check.hpp"

#include <algorithm>

namespace rover_can_bus
{

void HeartbeatCheck::note_request(BoardState & board, const Frame & frame)
{
  int64_t sum = 0;
  for (std::size_t i = 0; i < frame.length; ++i) {
    sum += frame.data[i];
  }
  board.requests[1] = board.requests[0];
  board.requests[0] = {sum, frame.stamp_ns};
}

bool HeartbeatCheck::reply_right(
  BoardState & board, const Frame & frame, const FrameType & type, bool right_length)
{
  bool right = right_length;
  if (right && !board.spec.heartbeat_request.empty()) {
    // little endian, as many bytes as the reply has, at most the 16 bits of the sum
    const bool wide = type.length > 1;
    const int64_t sum = frame.data[0] | (wide ? frame.data[1] << 8 : 0);
    const int64_t mask = wide ? 0xFFFF : 0xFF;
    right = false;
    for (const auto & request : board.requests) {
      if (request.sum >= 0 && (request.sum & mask) == sum) {
        board.heartbeat_delay = std::max<int64_t>(0, frame.stamp_ns - request.stamp_ns) * 1e-9;
        right = true;
        break;
      }
    }
  }
  return right;
}

}  // namespace rover_can_bus
