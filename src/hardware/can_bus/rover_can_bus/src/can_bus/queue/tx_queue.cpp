#include "rover_can_bus/can_bus/queue/tx_queue.hpp"

#include <algorithm>

namespace rover_can_bus
{
namespace
{

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

TxQueue::TxQueue(std::size_t event_capacity, int id_shift, BoardCounterTable * counts)
: capacity_(event_capacity), id_shift_(id_shift), counts_(counts) {}

bool TxQueue::push(const Frame & frame, Kind kind)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (kind == Kind::kCommand) {
      Command & slot = commands_[frame.id];
      if (slot.waiting && !slot.safe) {
        ++replaced_;  // the newest command takes the slot
        if (counts_) {
          ++counts_->of(frame.id >> id_shift_).replaced;
        }
      }
      slot = {frame, true, false, steady_ns()};
    } else if (kind == Kind::kEvent) {
      if (events_.size() >= capacity_) {
        return false;
      }
      events_.push_back(frame);
    } else {
      // Nothing accepted before the stop may reach its board after it.
      drop_waiting(frame.id >> id_shift_);
      // A repeated stop adds nothing, and must not pile up while the bus is lost.
      if (!stop_waiting(frame)) {
        stops_.push_back(frame);
      }
    }
  }
  ready_.notify_one();
  return true;
}

void TxQueue::drop_board(int board)
{
  std::lock_guard<std::mutex> lock(mutex_);
  drop_waiting(board);
}

void TxQueue::drop_waiting(int board)
{
  for (auto & entry : commands_) {
    if (entry.first >> id_shift_ == board) {
      entry.second.waiting = false;
    }
  }
  events_.erase(
    std::remove_if(
      events_.begin(), events_.end(),
      [this, board](const Frame & event) {return event.id >> id_shift_ == board;}),
    events_.end());
}

void TxQueue::push_safe(const Frame & frame)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    commands_[frame.id] = {frame, true, true};
  }
  ready_.notify_one();
}

void TxQueue::drop_safe(uint16_t id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = commands_.find(id);
  if (found != commands_.end() && found->second.safe) {
    found->second.waiting = false;
  }
}

void TxQueue::requeue_stop(const Frame & frame)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stop_waiting(frame)) {
      stops_.push_front(frame);
    }
  }
  ready_.notify_one();
}

bool TxQueue::stop_waiting(const Frame & frame) const
{
  return std::any_of(
    stops_.begin(), stops_.end(), [&frame](const Frame & other) {
      return other.id == frame.id && other.length == frame.length && other.data == frame.data;
    });
}

bool TxQueue::any_command() const
{
  return std::any_of(
    commands_.begin(), commands_.end(), [](const auto & entry) {return entry.second.waiting;});
}

bool TxQueue::pop(Frame & frame, std::chrono::nanoseconds timeout, Kind * kind)
{
  std::unique_lock<std::mutex> lock(mutex_);
  ready_.wait_for(
    lock, timeout,
    [this] {return closed_ || !stops_.empty() || !events_.empty() || any_command();});

  for (auto * queue : {&stops_, &events_}) {
    if (!queue->empty()) {
      if (kind) {
        *kind = queue == &stops_ ? Kind::kStop : Kind::kEvent;
      }
      frame = queue->front();
      queue->pop_front();
      return true;
    }
  }
  auto next = commands_.lower_bound(next_command_);
  for (std::size_t i = 0; i < commands_.size(); ++i, ++next) {
    if (next == commands_.end()) {
      next = commands_.begin();
    }
    if (next->second.waiting) {
      next->second.waiting = false;
      if (kind) {
        *kind = Kind::kCommand;
      }
      frame = next->second.frame;
      next_command_ = static_cast<uint16_t>(next->first + 1);
      return true;
    }
  }
  return false;
}

bool TxQueue::has_stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !stops_.empty();
}

void TxQueue::close()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
  }
  ready_.notify_all();
}

void TxQueue::clear_commands()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & entry : commands_) {
    entry.second.waiting = false;
  }
}

std::vector<uint16_t> TxQueue::keep_commands_since(int64_t limit_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<uint16_t> kept;
  for (auto & entry : commands_) {
    Command & command = entry.second;
    if (command.waiting && !command.safe && command.stamp_ns >= limit_ns) {
      kept.push_back(entry.first);
    } else {
      command.waiting = false;
    }
  }
  return kept;
}

uint64_t TxQueue::replaced()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return replaced_;
}

std::size_t TxQueue::clear_events()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const std::size_t count = events_.size();
  events_.clear();
  return count;
}

}  // namespace rover_can_bus
