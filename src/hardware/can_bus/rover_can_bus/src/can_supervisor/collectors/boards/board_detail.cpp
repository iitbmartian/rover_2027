// BoardDetail: rates against the class periods, the heartbeat reply and the decoded values.
#include "rover_can_bus/can_supervisor/collectors/boards/board_detail.hpp"

#include <cstdint>
#include <deque>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

// "0x1234": the hash written as the firmware's header writes it
std::string hash_text(int64_t value)
{
  std::ostringstream text;
  text << "0x" << std::hex << std::setw(4) << std::setfill('0') << value;
  return text.str();
}

// a lost or stopped board has no rate to judge
bool judged(const std::string & state)
{
  return state == "healthy" || state == "unhealthy" || state == "unknown";
}

}  // namespace

BoardDetail::BoardDetail(BoardOptions options)
: options_(options)
{
}

Report BoardDetail::of(
  const BoardPlan & plan, BoardSeen & seen, const std::string & state, double heartbeat_delay,
  double now, int64_t restarts) const
{
  if (seen.last.empty() && !seen.sent_sequence) {
    return Report{};
  }
  std::vector<Finding> findings;
  Values values;
  rates(plan, seen, state, now, findings, values);
  latency(heartbeat_delay, findings, values);
  reply(plan, seen, findings, values);
  values.set("restarts", std::to_string(restarts));
  ranges(plan, seen, values);
  return Report::of(findings, values);
}

void BoardDetail::rates(
  const BoardPlan & plan, BoardSeen & seen, const std::string & state, double now,
  std::vector<Finding> & findings, Values & values) const
{
  const double window = options_.rate_window;
  for (const FrameLayout * frame : plan.layout.frames_to("rx")) {
    const auto times = seen.times.find(frame->name);
    if (frame->period == 0.0 || times == seen.times.end() || times->second.empty()) {
      continue;
    }
    if (now - seen.first.at(frame->name) < window) {
      continue;
    }
    std::deque<double> & arrivals = times->second;
    while (!arrivals.empty() && arrivals.front() < now - window) {
      arrivals.pop_front();
    }
    const double measured = static_cast<double>(arrivals.size()) / window;
    const double expected = 1.0 / frame->period;
    values.set(frame->name + ".rate", fixed(measured, 1) + " Hz of " + general(expected) + " Hz");
    if (judged(state) && measured < options_.rate_fraction * expected) {
      const std::string of = " of " + fixed(expected, 0) + " Hz";
      findings.push_back({Level::kWarn, frame->name + " " + fixed(measured, 0) + of});
    }
  }
}

void BoardDetail::latency(double delay, std::vector<Finding> & findings, Values & values) const
{
  if (delay < 0) {
    return;
  }
  values.set("heartbeat_latency_ms", fixed(delay * 1000, 1));
  if (delay > options_.latency_warn) {
    findings.push_back({Level::kWarn, "heartbeat reply took " + fixed(delay * 1000, 0) + " ms"});
  }
}

void BoardDetail::reply(
  const BoardPlan & plan, const BoardSeen & seen, std::vector<Finding> & findings,
  Values & values)
{
  if (seen.reply.empty()) {
    return;
  }
  const std::string & heartbeat = plan.layout.heartbeat;
  for (const char * name : {"last_sequence", "overflows", "protocol_version"}) {
    if (const auto value = value_of(seen.reply, name)) {
      values.set(heartbeat + "." + name, fixed(*value, 0));
    }
  }
  if (const auto got_value = value_of(seen.reply, "config_hash")) {
    const std::string key = heartbeat + ".config_hash";
    const std::string got = hash_text(static_cast<int64_t>(*got_value));
    if (!plan.expected_hash) {
      values.set(key, got);
    } else if (static_cast<int64_t>(*got_value) == *plan.expected_hash) {
      values.set(key, got + " (the launch has the same)");
    } else {
      const std::string launch = hash_text(*plan.expected_hash);
      values.set(key, got + " (differs from the launch's " + launch + ")");
      const std::string text = "config_hash " + got + ", the launch has " + launch;
      findings.push_back({Level::kWarn, text + ": restart the node or reflash the board"});
    }
  }
  const auto last_sequence = value_of(seen.reply, "last_sequence");
  if (seen.sent_sequence && last_sequence) {
    const int64_t sent = static_cast<int64_t>(*seen.sent_sequence);
    const int64_t gap = sent - static_cast<int64_t>(*last_sequence);
    values.set("sequence_lag", std::to_string(((gap % 256) + 256) % 256));
  }
}

void BoardDetail::ranges(const BoardPlan & plan, const BoardSeen & seen, Values & values)
{
  for (const FieldRange & range : seen.ranges) {
    if (range.frame == plan.layout.heartbeat) {
      continue;  // its fields are shown by reply()
    }
    const auto last = value_of(seen.last.at(range.frame), range.field);
    if (!last) {
      continue;
    }
    const std::string unit = plan.layout.frame(range.frame)->field(range.field)->unit;
    const std::string span = "(min " + general(range.low, 4) + ", max " + general(range.high, 4);
    values.set(range.frame + "." + range.field, general(*last, 4) + " " + unit + " " + span + ")");
  }
}

}  // namespace rover_can_bus::supervisor
