#include "rover_can_bus/can_bus/heartbeat/heartbeats.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace rover_can_bus
{

namespace
{

int64_t to_ns(double seconds) {return static_cast<int64_t>(seconds * 1e9);}

std::string where(const HeartbeatSpec & spec)
{
  return " (node " + std::to_string(spec.node_id) + ")";
}

void check(const HeartbeatSpec & spec, int id_shift)
{
  if (!(spec.period > 0.0 && std::isfinite(spec.period))) {
    throw std::invalid_argument("heartbeat.period: must be above 0" + where(spec));
  }
  if (spec.type >= (1 << id_shift)) {
    throw std::invalid_argument("heartbeat.type: does not fit the id" + where(spec));
  }
  if (spec.length > kMaxData) {
    throw std::invalid_argument("heartbeat.length: above 8 bytes" + where(spec));
  }
  if (spec.value_max < 0 || spec.value_max > INT32_MAX) {
    throw std::invalid_argument("heartbeat.value_max: must be 0 to 2147483647" + where(spec));
  }
  if (spec.while_type >= (1 << id_shift) || spec.while_type < -1) {
    throw std::invalid_argument("heartbeat.while_type: -1 or a type of the id" + where(spec));
  }
  if (spec.while_type >= 0 && !(spec.while_timeout > 0.0 && std::isfinite(spec.while_timeout))) {
    throw std::invalid_argument("heartbeat.while_timeout: must be above 0" + where(spec));
  }
}

}  // namespace

Heartbeats::Heartbeats(const std::vector<HeartbeatSpec> & specs, int id_shift)
: id_shift_(id_shift), by_node_(256, nullptr)
{
  for (const HeartbeatSpec & spec : specs) {
    check(spec, id_shift);
    if (by_node_[spec.node_id] != nullptr) {
      throw std::invalid_argument("heartbeat: node listed twice" + where(spec));
    }
    codec::Message message;
    message.type = spec.type;
    message.length = spec.length;
    message.fields = {spec.first, spec.second};
    for (const codec::Field & field : message.fields) {
      if (field.offset < 0 || field.offset + codec::size_of(field.type) > spec.length) {
        throw std::invalid_argument("heartbeat.offset: a field is outside the frame" + where(spec));
      }
    }
    // the largest numbers have to fit both fields, or a board would be sent others than drawn
    const double top = static_cast<double>(spec.value_max);
    if (!codec::write(message, {top, top})) {
      throw std::invalid_argument(
        "heartbeat.value_max: " + std::to_string(spec.value_max) +
        " does not fit the two fields in " + std::to_string(spec.length) + " bytes" + where(spec));
    }
    boards_.push_back(
      std::make_unique<Board>(
        spec, std::move(message), to_ns(spec.period), to_ns(spec.while_timeout)));
    by_node_[spec.node_id] = boards_.back().get();
  }
}

std::vector<Frame> Heartbeats::due(int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(*mutex_);
  std::vector<Frame> out;
  for (auto & board : boards_) {
    if (now_ns < board->next_ns) {
      continue;
    }
    if (board->spec.while_type >= 0) {
      const bool fresh = board->heard_any.load(std::memory_order_acquire) &&
        now_ns - board->heard_ns.load(std::memory_order_relaxed) <= board->timeout_ns;
      if (!fresh) {
        continue;  // due as soon as it streams
      }
    }
    board->source.next();
    const auto [first, second] = board->source.numbers();
    const auto data = codec::write(board->message, {first, second});
    if (!data) {
      continue;  // checked at construction
    }
    Frame frame;
    frame.id = make_id(board->spec.node_id, board->spec.type, id_shift_);
    frame.length = board->spec.length;
    std::copy_n(data->begin(), kMaxData, frame.data.begin());
    out.push_back(frame);
    // from the last due time, so that a late timer does not stretch the period; but not a burst
    const int64_t period_ns = board->period_ns;
    board->next_ns += period_ns;
    if (board->next_ns <= now_ns) {
      board->next_ns = now_ns + period_ns;
    }
  }
  return out;
}

Heartbeats::Board & Heartbeats::board_of(uint8_t node_id, const char * parameter)
{
  Board * board = by_node_[node_id];
  if (board == nullptr) {
    throw std::invalid_argument(
      std::string(parameter) + ": no heartbeat is set for node " + std::to_string(node_id));
  }
  return *board;
}

void Heartbeats::set_period(uint8_t node_id, double seconds)
{
  Board & board = board_of(node_id, "heartbeat.period");
  if (!(seconds > 0.0 && std::isfinite(seconds) && seconds <= 1e6)) {
    throw std::invalid_argument("heartbeat.period: must be above 0" + where(board.spec));
  }
  board.period_ns = to_ns(seconds);
}

void Heartbeats::set_value_max(uint8_t node_id, int64_t value_max)
{
  Board & board = board_of(node_id, "heartbeat.value_max");
  if (value_max < 0 || value_max > INT32_MAX) {
    throw std::invalid_argument(
      "heartbeat.value_max: must be 0 to 2147483647" + where(board.spec));
  }
  std::lock_guard<std::mutex> lock(*mutex_);
  const double top = static_cast<double>(value_max);
  if (!codec::write(board.message, {top, top})) {
    throw std::invalid_argument(
      "heartbeat.value_max: " + std::to_string(value_max) + " does not fit the two fields" +
      where(board.spec));
  }
  board.source.set_value_max(static_cast<int>(value_max));
  board.spec.value_max = value_max;
}

void Heartbeats::heard(uint8_t node_id, uint8_t type, int64_t now_ns)
{
  Board * board = by_node_[node_id];
  if (board == nullptr || board->spec.while_type != type) {
    return;
  }
  board->heard_ns.store(now_ns, std::memory_order_relaxed);
  board->heard_any.store(true, std::memory_order_release);
}

}  // namespace rover_can_bus
