#include "rover_can_bus/can_manager/health/bus_monitor.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include "rover_can_bus/board_rules/value_checks.hpp"
#include "rover_can_bus/can_manager/health/board_checks.hpp"
#include "rover_can_bus/can_manager/health/heartbeat_check.hpp"

namespace rover_can_bus
{

BusMonitor::BusMonitor(
  const MonitorOptions & options, const std::vector<BoardSpec> & boards, double now)
: options_(options), rules_(options.good_before_healthy),
  load_(options.bitrate, options.stuff_factor, now)
{
  if (options.id_shift < kIdBits - 8 || options.id_shift > 8) {
    fail("id_shift", std::to_string(options.id_shift) + " is not in 3 to 8");
  }
  positive("bitrate", static_cast<double>(options.bitrate));
  if (!(options.stuff_factor >= 1.0 && options.stuff_factor <= 2.0)) {
    fail("stuff_factor", std::to_string(options.stuff_factor) + " is not in 1 to 2");
  }
  if (options.good_before_healthy < 1) {
    fail("good_before_healthy", "is below 1");
  }
  if (boards.empty()) {
    fail("devices", "empty, pass the parameter file configs/can/manager.yaml");
  }
  by_node_.fill(-1);
  for (const auto & spec : boards) {
    check_board(spec, options.id_shift);
    if (index_of(spec.name) >= 0) {
      fail("devices", "'" + spec.name + "' is listed twice");
    }
    int & slot = by_node_[static_cast<std::size_t>(spec.node_id)];
    if (slot >= 0) {
      fail("device." + spec.name + ".node_id",
        std::to_string(spec.node_id) + " is used by another device");
    }
    slot = static_cast<int>(boards_.size());
    BoardState board;
    board.spec = spec;
    board.since = now;
    for (const auto & type : spec.types) {
      board.types.push_back({type, Tally{}});
    }
    boards_.push_back(std::move(board));
  }
}

void BusMonitor::set_timeouts(const std::vector<BoardSpec> & boards)
{
  for (std::size_t i = 0; i < boards.size() && i < boards_.size(); ++i) {
    boards_[i].spec.heartbeat_timeout = boards[i].heartbeat_timeout;
    boards_[i].spec.silent_after = boards[i].silent_after;
  }
}

int BusMonitor::index_of(const std::string & name) const
{
  for (std::size_t i = 0; i < boards_.size(); ++i) {
    if (boards_[i].spec.name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void BusMonitor::frame(const Frame & frame, double now)
{
  ++bus_.frames;
  bus_.bytes += frame.length;
  load_.add_frame(frame.length);

  const int shift = static_cast<int>(options_.id_shift);
  const int index = by_node_[id_node(frame.id, shift)];
  if (index < 0) {
    ++bus_.unknown_ids;
    if (bus_.unknown_can_ids.size() < kUnknownIdsKept) {
      bus_.unknown_can_ids.insert(frame.id);
    }
    return;
  }
  BoardState & board = boards_[static_cast<std::size_t>(index)];

  const int64_t number = id_type(frame.id, shift);
  const TypeMatch match = FrameTally::classify(board.types, number, frame.length);
  const FrameType type = match.found->type;
  FrameTally::add(match.found->tally, frame.length, now);

  bool right_length = true;
  if (match.unknown) {
    ++board.unknown_types;
  } else {
    right_length = type.sent ? frame.length == type.length : frame.length >= type.length;
    if (!right_length) {
      ++board.wrong_lengths;
    }
  }

  if (type.sent) {
    FrameTally::add(board.tx, frame.length, now);
    if (right_length && type.name == board.spec.heartbeat_request) {
      board.last_request = now;
      HeartbeatCheck::note_request(board, frame);
    }
  } else {
    received(board, frame, type, right_length, now);
  }
}

void BusMonitor::received(
  BoardState & board, const Frame & frame, const FrameType & type, bool right_length, double now)
{
  const BoardSpec & spec = board.spec;
  const bool heard = board.rx.last >= board.since;
  const bool resumed = !heard || now - board.rx.last > spec.silent_after;
  FrameTally::add(board.rx, frame.length, now);
  if (resumed) {
    board.alive_since = now;
  }
  if (spec.heartbeat.empty()) {
    if (resumed) {
      board.streak = 0;
    }
    ++board.streak;
    return;
  }
  if (type.name != spec.heartbeat) {
    return;
  }

  const bool right = HeartbeatCheck::reply_right(board, frame, type, right_length);
  board.wrong = !right;
  if (!right) {
    ++board.wrong_heartbeats;
    board.streak = 0;
    return;
  }
  if (board.last_good < board.since || now - board.last_good > spec.heartbeat_timeout) {
    board.streak = 0;
  }
  ++board.streak;
  board.last_good = now;
}

void BusMonitor::set_stopped(std::size_t board, bool stopped)
{
  boards_.at(board).stopped = stopped;
}

std::vector<HealthChange> BusMonitor::evaluate(double now)
{
  std::vector<HealthChange> changes;
  for (std::size_t i = 0; i < boards_.size(); ++i) {
    BoardState & board = boards_[i];
    const Health before = board.health;
    rules_.judge(board, now);
    if (board.health != before) {
      changes.push_back({i, before, board.health, board.reason});
    }
  }
  return changes;
}

void BusMonitor::roll(double now)
{
  const double elapsed = load_.elapsed(now);
  if (elapsed <= 0.0) {
    return;
  }
  for (auto & board : boards_) {
    FrameTally::roll(board.rx, elapsed);
    FrameTally::roll(board.tx, elapsed);
    for (auto & type : board.types) {
      FrameTally::roll(type.tally, elapsed);
    }
  }
  bus_.load = load_.close(now);
}

void BusMonitor::reset_counts()
{
  for (auto & board : boards_) {
    FrameTally::reset(board.rx);
    FrameTally::reset(board.tx);
    for (auto & type : board.types) {
      FrameTally::reset(type.tally);
    }
    board.unknown_types = board.wrong_lengths = board.wrong_heartbeats = 0;
  }
  const double load = bus_.load;
  bus_ = BusCounts{};
  bus_.load = load;
}

}  // namespace rover_can_bus
