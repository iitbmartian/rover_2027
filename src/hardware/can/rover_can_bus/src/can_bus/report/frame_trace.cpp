#include "rover_can_bus/can_bus/report/frame_trace.hpp"

#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus
{

bool FrameTrace::valid_direction(const std::string & direction)
{
  return direction == "rx" || direction == "tx" || direction == "both";
}

void FrameTrace::set(
  const std::vector<std::string> & boards, const std::string & direction, double throttle)
{
  if (!valid_direction(direction)) {
    throw std::invalid_argument("trace.direction: '" + direction + "' is not rx, tx or both");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  boards_.clear();
  for (const std::string & board : boards) {
    if (!board.empty()) {
      boards_.insert(board);
    }
  }
  rx_ = direction != "tx";
  tx_ = direction != "rx";
  throttle_ns_ = static_cast<int64_t>(throttle * 1e9);
  last_ns_.clear();
  active_ = !boards_.empty();
}

void FrameTrace::rx(const std::string & board, const Frame & frame, int64_t now_ns)
{
  if (active_) {
    log(TraceDirection::kRx, board, frame, now_ns);
  }
}

void FrameTrace::tx(const std::string & board, const Frame & frame, int64_t now_ns)
{
  if (active_) {
    log(TraceDirection::kTx, board, frame, now_ns);
  }
}

void FrameTrace::log(
  TraceDirection direction, const std::string & board, const Frame & frame, int64_t now_ns)
{
  const bool is_rx = direction == TraceDirection::kRx;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (boards_.count(board) == 0 || !(is_rx ? rx_ : tx_)) {
      return;
    }
    const auto key = std::make_pair(board, is_rx ? 0 : 1);
    const auto last = last_ns_.find(key);
    if (last != last_ns_.end() && now_ns - last->second < throttle_ns_) {
      return;
    }
    last_ns_[key] = now_ns;
  }
  std::string line = board + (is_rx ? " rx" : " tx") + " type " +
    std::to_string(id_type(frame.id, id_shift_)) + " length " + std::to_string(frame.length) +
    " data";
  for (int i = 0; i < frame.length && i < static_cast<int>(kMaxData); ++i) {
    char byte[4];
    std::snprintf(byte, sizeof(byte), " %02X", frame.data[i]);
    line += byte;
  }
  sink_(direction, line);
}

}  // namespace rover_can_bus
