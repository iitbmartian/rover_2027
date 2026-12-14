#include "rover_can_bus/can_manager/health/health_rules.hpp"

#include <algorithm>
#include <cstdio>
#include <string>

namespace rover_can_bus
{
namespace
{

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2g s", value);
  return text;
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

void HealthRules::judge(BoardState & board, double now) const
{
  const BoardSpec & spec = board.spec;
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
      } else if (board.streak >= good_before_healthy_ &&  // NOLINT(readability/braces)
        board.health != Health::kHealthy)
      {
        become(Health::kHealthy, beats ? "heartbeat ok" : "frames arriving");
      }
    }
  }
}

}  // namespace rover_can_bus
