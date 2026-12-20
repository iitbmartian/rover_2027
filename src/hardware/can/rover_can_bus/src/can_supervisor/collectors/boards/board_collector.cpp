// BoardCollector: arrival times, newest values, ranges, replies and restarts of each board.
#include "rover_can_bus/can_supervisor/collectors/boards/board_collector.hpp"

#include <algorithm>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

BoardCollector::BoardCollector(const std::vector<BoardPlan> & plans, BoardOptions options)
: options_(options), detail_(options)
{
  for (const BoardPlan & plan : plans) {
    plans_[plan.name] = plan;
    seen_[plan.name] = BoardSeen();
  }
}

void BoardCollector::set_options(const BoardOptions & options)
{
  options_ = options;
  detail_ = BoardDetail(options);
}

void BoardCollector::take(
  const std::string & board, const std::string & direction, int64_t frame_type,
  const std::vector<uint8_t> & data, double now)
{
  const auto plan = plans_.find(board);
  if (plan == plans_.end()) {
    return;
  }
  const FrameLayout * layout = layout_of(plan->second, direction, frame_type);
  if (layout == nullptr || static_cast<int64_t>(data.size()) != layout->length) {
    return;
  }
  BoardSeen & seen = seen_.at(board);
  if (direction == "tx") {
    take_sent(seen, *layout, data);
    return;
  }
  const Decoded values = layout->decode(data);
  seen.times[layout->name].push_back(now);
  seen.first.emplace(layout->name, now);  // the first arrival stays
  seen.last[layout->name] = values;
  take_values(seen, layout->name, values);
  if (layout->name == plan->second.layout.heartbeat) {
    take_reply(seen, plan->second, values, now);
  }
}

int64_t BoardCollector::restarts_recent(const std::string & board, double now)
{
  const auto seen = seen_.find(board);
  if (seen == seen_.end()) {
    return 0;
  }
  std::deque<double> & restarts = seen->second.restarts;
  while (!restarts.empty() && now - restarts.front() > options_.restart_window) {
    restarts.pop_front();
  }
  return static_cast<int64_t>(restarts.size());
}

Report BoardCollector::detail(
  const std::string & board, const std::string & state, double heartbeat_delay, double now)
{
  const auto seen = seen_.find(board);
  if (seen == seen_.end()) {
    return Report{};
  }
  const int64_t restarts = restarts_recent(board, now);
  return detail_.of(plans_.at(board), seen->second, state, heartbeat_delay, now, restarts);
}

const FrameLayout * BoardCollector::layout_of(
  const BoardPlan & plan, const std::string & direction, int64_t frame_type)
{
  for (const FrameLayout * frame : plan.layout.frames_to(direction)) {
    if (frame->type == frame_type) {
      return frame;
    }
  }
  return nullptr;
}

void BoardCollector::take_sent(
  BoardSeen & seen, const FrameLayout & layout, const std::vector<uint8_t> & data)
{
  if (layout.field("sequence") != nullptr) {
    seen.sent_sequence = value_of(layout.decode(data), "sequence");
  }
}

void BoardCollector::take_values(
  BoardSeen & seen, const std::string & frame, const Decoded & values)
{
  for (const auto & item : values) {
    const std::string & field = item.first;
    const std::optional<double> & value = item.second;
    if (!value) {
      continue;
    }
    const auto same = [&](const FieldRange & r) {return r.frame == frame && r.field == field;};
    const auto range = std::find_if(seen.ranges.begin(), seen.ranges.end(), same);
    if (range == seen.ranges.end()) {
      seen.ranges.push_back({frame, field, *value, *value});
    } else {
      range->low = std::min(range->low, *value);
      range->high = std::max(range->high, *value);
    }
  }
}

void BoardCollector::take_reply(
  BoardSeen & seen, const BoardPlan & plan, const Decoded & values, double now)
{
  seen.reply = values;
  const auto state = value_of(values, "state");
  if (!plan.layout.restarted_bit || !state) {
    return;
  }
  const bool restarted = ((static_cast<int64_t>(*state) >> *plan.layout.restarted_bit) & 1) != 0;
  if (restarted && !seen.restarted) {
    seen.restarts.push_back(now);
  }
  seen.restarted = restarted;
}

}  // namespace rover_can_bus::supervisor
