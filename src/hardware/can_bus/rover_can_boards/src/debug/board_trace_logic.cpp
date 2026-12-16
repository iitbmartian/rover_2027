#include "rover_can_boards/debug/board_trace.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace rover_can_boards
{

bool BoardTrace::valid_direction(const std::string & direction)
{
  return direction == "rx" || direction == "tx" || direction == "both" || direction == "none";
}

void BoardTrace::set(const std::string & direction, double throttle)
{
  if (!valid_direction(direction)) {
    throw std::invalid_argument(
            "trace.direction: '" + direction + "' is not rx, tx, both or none");
  }
  if (!(throttle >= 0.0 && std::isfinite(throttle))) {
    throw std::invalid_argument("trace.throttle: must be 0 or above");
  }
  direction_ = direction;
  throttle_ = throttle;
  rx_ = direction == "rx" || direction == "both";
  tx_ = direction == "tx" || direction == "both";
  throttle_ns_ = static_cast<int64_t>(throttle * 1e9);
  rx_logged_ = false;
  tx_logged_ = false;
}

bool BoardTrace::due(TraceSide side, int64_t now_ns)
{
  const bool is_rx = side == TraceSide::kRx;
  if (!(is_rx ? rx_ : tx_)) {
    return false;
  }
  bool & logged = is_rx ? rx_logged_ : tx_logged_;
  int64_t & last = is_rx ? rx_last_ns_ : tx_last_ns_;
  if (logged && now_ns - last < throttle_ns_) {
    return false;
  }
  logged = true;
  last = now_ns;
  return true;
}

std::string BoardTrace::line(TraceSide side, const TracedFrame & frame) const
{
  std::string text = board_ + (side == TraceSide::kRx ? " rx " : " tx ") + frame.name + " type " +
    std::to_string(frame.type) + " length " + std::to_string(frame.length) + " data";
  for (int i = 0; i < frame.length && i < static_cast<int>(frame.data.size()); ++i) {
    char byte[4];
    std::snprintf(byte, sizeof(byte), " %02X", frame.data[i]);
    text += byte;
  }
  char number[32];
  for (std::size_t i = 0; i < frame.values.size(); ++i) {
    const TracedValue & value = frame.values[i];
    std::snprintf(number, sizeof(number), "%g", value.value);
    text += (i == 0 ? " | " : ", ") + value.name + " " + number +
      (value.unit.empty() ? "" : " " + value.unit);
  }
  return text;
}

}  // namespace rover_can_boards
