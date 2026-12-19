#include "rover_can_bus/can_manager/health/frame_tally.hpp"

#include <algorithm>

namespace rover_can_bus
{

void FrameTally::add(Tally & tally, std::size_t bytes, double now)
{
  if (tally.last >= 0.0) {
    tally.longest_gap = std::max(tally.longest_gap, now - tally.last);
  }
  tally.last = now;
  ++tally.frames;
  tally.bytes += bytes;
}

void FrameTally::roll(Tally & tally, double elapsed)
{
  tally.recent_frames = tally.frames - tally.window_frames;
  tally.recent_bytes = tally.bytes - tally.window_bytes;
  tally.rate = static_cast<double>(tally.recent_frames) / elapsed;
  tally.window_frames = tally.frames;
  tally.window_bytes = tally.bytes;
}

void FrameTally::reset(Tally & tally)
{
  const double last = tally.last;  // the health rests on it
  tally = Tally{};
  tally.last = last;
}

TypeMatch FrameTally::classify(std::vector<TypeTally> & types, int64_t number, int64_t length)
{
  const auto matches = [number](const TypeTally & t) {return t.type.type == number;};
  auto found = std::find_if(types.begin(), types.end(), matches);
  if (found != types.end()) {
    const auto other = std::find_if(found + 1, types.end(), matches);
    if (other != types.end()) {
      const TypeTally & sent = found->type.sent ? *found : *other;
      const bool is_sent = length == sent.type.length;
      if (found->type.sent != is_sent) {
        found = other;
      }
    }
  }
  const bool unknown = found == types.end() || found->type.name == "unknown";
  if (found == types.end()) {
    // taken as the board's: the driver sends only what its table lists
    found = types.insert(found, {FrameType{"unknown", number, -1, false}, Tally{}});
  }
  return {&*found, unknown};
}

}  // namespace rover_can_bus
