#include "rover_can/health.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>

namespace rover_can
{
namespace
{

// Bits of a standard data frame without stuffing, the space to the next one included (CAN 2.0A).
constexpr double kFrameBits = 47.0;
constexpr int kIdBits = 11;

[[noreturn]] void fail(const std::string & parameter, const std::string & what)
{
  throw std::invalid_argument(parameter + ": " + what);
}

void positive(const std::string & parameter, double value)
{
  if (!std::isfinite(value) || value <= 0.0 || value > 1e6) {
    fail(parameter, std::to_string(value) + " is not above zero (and at most 1e6)");
  }
}

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2g s", value);
  return text;
}

void add(Tally & tally, std::size_t bytes, double now)
{
  if (tally.last >= 0.0) {
    tally.longest_gap = std::max(tally.longest_gap, now - tally.last);
  }
  tally.last = now;
  ++tally.frames;
  tally.bytes += bytes;
}

void roll_tally(Tally & tally, double elapsed)
{
  tally.recent_frames = tally.frames - tally.window_frames;
  tally.recent_bytes = tally.bytes - tally.window_bytes;
  tally.rate = static_cast<double>(tally.recent_frames) / elapsed;
  tally.window_frames = tally.frames;
  tally.window_bytes = tally.bytes;
}

void reset_tally(Tally & tally)
{
  const double last = tally.last;  // the health rests on it
  tally = Tally{};
  tally.last = last;
}

void check_board(const BoardSpec & board, int64_t id_shift)
{
  const std::string key = "device." + board.name;
  const int64_t max_node = (1 << (kIdBits - id_shift)) - 1;
  const int64_t max_type = (1 << id_shift) - 1;
  if (board.node_id < 0 || board.node_id > max_node) {
    fail(key + ".node_id", std::to_string(board.node_id) + " is not in 0 to " +
      std::to_string(max_node));
  }
  positive(key + ".heartbeat_timeout", board.heartbeat_timeout);
  positive(key + ".silent_after", board.silent_after);
  std::array<std::map<int64_t, int64_t>, 2> types;  // received and sent: type -> length
  bool heartbeat = board.heartbeat.empty();
  bool request = board.heartbeat_request.empty();
  for (const auto & type : board.types) {
    const std::string message = key + " message " + type.name;
    if (type.type < 0 || type.type > max_type) {
      fail(message + ".type", std::to_string(type.type) + " is not in 0 to " +
        std::to_string(max_type));
    }
    if (type.length < 0 || type.length > static_cast<int64_t>(kMaxData)) {
      fail(message + ".length", std::to_string(type.length) + " is not in 0 to 8");
    }
    if (!types[type.sent ? 1 : 0].emplace(type.type, type.length).second) {
      fail(message + ".type", std::to_string(type.type) + " is used twice for this board");
    }
    // sent and received under one type: only the length tells the two apart
    const auto other = types[type.sent ? 0 : 1].find(type.type);
    if (other != types[type.sent ? 0 : 1].end() && other->second == type.length) {
      fail(message + ".length", "type " + std::to_string(type.type) +
        " is sent and received, so the two lengths must differ");
    }
    heartbeat = heartbeat || (!type.sent && type.name == board.heartbeat);
    request = request || (type.sent && type.name == board.heartbeat_request);
  }
  if (!heartbeat) {
    fail(key + " heartbeat", "'" + board.heartbeat + "' is not a received message of its class");
  }
  if (!request) {
    fail(key + " heartbeat_request",
      "'" + board.heartbeat_request + "' is not a sent message of its class");
  }
  if (board.heartbeat.empty() && !board.heartbeat_request.empty()) {
    fail(key + " heartbeat_request", "without a heartbeat");
  }
  if (!board.heartbeat_request.empty()) {
    for (const auto & type : board.types) {
      if (!type.sent && type.name == board.heartbeat && type.length < 1) {
        fail(key + " heartbeat", "a reply that holds the sum has at least 1 byte");
      }
    }
  }
}

}  // namespace

const char * health_name(Health health)
{
  switch (health) {
    case Health::kHealthy: return "healthy";
    case Health::kUnhealthy: return "unhealthy";
    case Health::kLost: return "lost";
    case Health::kStopped: return "stopped";
    default: return "unknown";
  }
}

BusMonitor::BusMonitor(
  const MonitorOptions & options, const std::vector<BoardSpec> & boards, double now)
: options_(options), window_start_(now)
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
  window_bits_ += (kFrameBits + 8.0 * frame.length) * options_.stuff_factor;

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

  // The direction comes from the type: on one machine the socket cannot tell the two apart. A type
  // listed both ways is sent when the length is the sent one.
  const int64_t number = id_type(frame.id, shift);
  const auto matches = [number](const TypeTally & t) {return t.type.type == number;};
  auto found = std::find_if(board.types.begin(), board.types.end(), matches);
  if (found != board.types.end()) {
    const auto other = std::find_if(found + 1, board.types.end(), matches);
    if (other != board.types.end()) {
      const TypeTally & sent = found->type.sent ? *found : *other;
      const bool is_sent = static_cast<int64_t>(frame.length) == sent.type.length;
      if (found->type.sent != is_sent) {
        found = other;
      }
    }
  }
  const bool unknown = found == board.types.end() || found->type.name == "unknown";
  if (found == board.types.end()) {
    // taken as the board's: the driver sends only what its table lists
    found = board.types.insert(found, {FrameType{"unknown", number, -1, false}, Tally{}});
  }
  const FrameType type = found->type;
  add(found->tally, frame.length, now);

  bool right_length = true;
  if (unknown) {
    ++board.unknown_types;
  } else {
    right_length = type.sent ? frame.length == type.length : frame.length >= type.length;
    if (!right_length) {
      ++board.wrong_lengths;
    }
  }

  if (type.sent) {
    add(board.tx, frame.length, now);
    if (right_length && type.name == board.spec.heartbeat_request) {
      board.last_request = now;
      requested(board, frame);
    }
  } else {
    received(board, frame, type, right_length, now);
  }
}

void BusMonitor::requested(BoardState & board, const Frame & frame)
{
  int64_t sum = 0;
  for (std::size_t i = 0; i < frame.length; ++i) {
    sum += frame.data[i];
  }
  board.requests[1] = board.requests[0];
  board.requests[0] = {sum, frame.stamp_ns};
}

void BusMonitor::received(
  BoardState & board, const Frame & frame, const FrameType & type, bool right_length, double now)
{
  const BoardSpec & spec = board.spec;
  const bool heard = board.rx.last >= board.since;
  const bool resumed = !heard || now - board.rx.last > spec.silent_after;
  add(board.rx, frame.length, now);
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

  bool right = right_length;
  if (right && !spec.heartbeat_request.empty()) {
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
    const BoardSpec & spec = board.spec;
    const Health before = board.health;
    const auto become = [&board](Health health, const std::string & reason) {
        if (health != board.health) {
          board.streak = 0;  // earned again from here
        }
        board.health = health;
        board.reason = reason;
      };

    if (board.stopped) {
      become(Health::kStopped, "stopped by command");
    } else if (board.health == Health::kStopped) {
      board.since = now;
      board.alive_since = board.last_good = board.last_request = -1.0;
      board.wrong = false;
      board.requests = {};
      become(Health::kUnknown, "started, not heard yet");
    } else {
      const bool heard = board.rx.last >= board.since;
      if (now - (heard ? board.rx.last : board.since) > spec.silent_after) {
        become(
          Health::kLost,
          (heard ? "no frame for more than " : "never heard for more than ") +
          seconds(spec.silent_after));
      } else if (heard) {
        const bool beats = !spec.heartbeat.empty();
        const double reference = std::max(board.last_good, board.alive_since);
        if (beats && now - reference > spec.heartbeat_timeout) {
          std::string why = "no heartbeat for more than " + seconds(spec.heartbeat_timeout);
          if (!spec.heartbeat_request.empty() &&
            (board.last_request < board.since ||
            now - board.last_request > spec.heartbeat_timeout))
          {
            why += ", none is being sent to it";
          } else if (board.wrong) {
            why = "wrong heartbeat reply for more than " + seconds(spec.heartbeat_timeout);
          }
          become(Health::kUnhealthy, why);
        } else if (board.streak >= options_.good_before_healthy &&  // NOLINT(readability/braces)
          board.health != Health::kHealthy)
        {
          become(Health::kHealthy, beats ? "heartbeat ok" : "frames arriving");
        }
      }
    }
    if (board.health != before) {
      changes.push_back({i, before, board.health, board.reason});
    }
  }
  return changes;
}

void BusMonitor::roll(double now)
{
  const double elapsed = now - window_start_;
  if (elapsed <= 0.0) {
    return;
  }
  for (auto & board : boards_) {
    roll_tally(board.rx, elapsed);
    roll_tally(board.tx, elapsed);
    for (auto & type : board.types) {
      roll_tally(type.tally, elapsed);
    }
  }
  bus_.load = std::min(1.0, window_bits_ / (static_cast<double>(options_.bitrate) * elapsed));
  window_bits_ = 0.0;
  window_start_ = now;
}

void BusMonitor::reset_counts()
{
  for (auto & board : boards_) {
    reset_tally(board.rx);
    reset_tally(board.tx);
    for (auto & type : board.types) {
      reset_tally(type.tally);
    }
    board.unknown_types = board.wrong_lengths = board.wrong_heartbeats = 0;
  }
  const double load = bus_.load;
  bus_ = BusCounts{};
  bus_.load = load;
}

std::string board_lines(
  const BusMonitor & monitor, const std::vector<std::string> & wanted, double now)
{
  std::string text;
  for (const auto & board : monitor.boards()) {
    if (!wanted.empty() &&
      std::find(wanted.begin(), wanted.end(), board.spec.name) == wanted.end())
    {
      continue;
    }
    char age[32] = "never";
    if (board.rx.last >= 0.0) {
      std::snprintf(age, sizeof(age), "%.2f s ago", now - board.rx.last);
    }
    char line[256];
    std::snprintf(
      line, sizeof(line),
      "%-9s %-9s rx %" PRIu64 " (%.0f/s), tx %" PRIu64 " (%.0f/s), heard %s, gap %.2f s, "
      "bad %" PRIu64 ": ",
      board.spec.name.c_str(), health_name(board.health),
      static_cast<uint64_t>(board.rx.frames), board.rx.rate,
      static_cast<uint64_t>(board.tx.frames), board.tx.rate, age,
      board.rx.longest_gap,
      static_cast<uint64_t>(
        board.unknown_types + board.wrong_lengths + board.wrong_heartbeats));
    text += line + board.reason;
    if (board.heartbeat_delay >= 0.0) {
      std::snprintf(line, sizeof(line), " (reply %.1f ms)", board.heartbeat_delay * 1e3);
      text += line;
    }
    text += "\n";
  }
  return text;
}

}  // namespace rover_can
