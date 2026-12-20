#include "rover_can_bus/can_bus/driver/board_gate.hpp"

#include <algorithm>
#include <functional>
#include <iterator>

namespace rover_can_bus
{

std::vector<Frame> BoardGate::open_safe() const
{
  auto frames = feed_.watchdog.all_safe();
  frames.erase(
    std::remove_if(
      frames.begin(), frames.end(), [this](const Frame & f) {return closed(gate(f.id));}),
    frames.end());
  return frames;
}

void BoardGate::set(uint8_t node, bool enable)
{
  std::lock_guard<std::mutex> lock(feed_.mutex);
  std::atomic<uint32_t> & gate = gates_[node];
  if (closed(gate.load()) != enable) {
    return;  // already so
  }
  if (enable) {
    feed_.watchdog.reset_board(node, id_shift_);  // old commands are forgotten
    ++gate;
    events_.post(EventSource::kTx, node, "board started");
    return;
  }
  ++gate;
  events_.post(EventSource::kTx, node, "board stopped");
  restarts_.forget(node);  // starting it again is no restart
  if (feed_.running) {
    say_goodbye(node);
  }
}

void BoardGate::say_goodbye(uint8_t node)
{
  const auto of_board = [this, node](const Frame & f) {return board_of(f.id) == node;};
  std::vector<Frame> last = feed_.watchdog.all_safe();
  last.erase(std::remove_if(last.begin(), last.end(), std::not_fn(of_board)), last.end());
  std::vector<Frame> waiting;
  std::copy_if(
    feed_.pending_safe.begin(), feed_.pending_safe.end(), std::back_inserter(waiting), of_board);
  merge(last, waiting);
  feed_.pending_safe.erase(
    std::remove_if(feed_.pending_safe.begin(), feed_.pending_safe.end(), of_board),
    feed_.pending_safe.end());
  feed_.queue->drop_board(node);
  for (Frame & frame : last) {
    frame.passes_gate = true;
    feed_.queue->push(frame, Kind::kStop);
  }
}

}  // namespace rover_can_bus
