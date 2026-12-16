// The last events of a board node: heartbeat verdict changes, brake changes and refusals, kept in
// a small ring (rover_can_bus's EventLog). Time passed in.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/can_bus/report/event_log.hpp"

namespace rover_can_boards
{

// A verdict or a brake state that is told again without a change adds nothing; a refusal that
// repeats the newest event only counts up (x3).
//
// Example:
//   BoardEvents events(20);
//   events.heartbeat(false, "no heartbeat reply yet", now_ns);
//   events.heartbeat(true, "", now_ns);   // "heartbeat ready"
//   events.brake(true, now_ns);           // "brake engaged"
//   events.restarted("stopped, rebuilt", now_ns);   // "restart: stopped, rebuilt"
//   events.commands_resumed(now_ns);      // "zero command received, commands pass again"
//   const auto recent = events.recent();  // oldest first
class BoardEvents
{
public:
  explicit BoardEvents(std::size_t capacity)
  : log_(capacity) {}

  void set_capacity(std::size_t capacity) {log_.set_capacity(capacity);}

  void heartbeat(bool ready, const std::string & reason, int64_t now_ns);
  void brake(bool engaged, int64_t now_ns);

  // side is "rx" or "tx".
  void refusal(const std::string & side, const std::string & why, int64_t now_ns);

  // A restart of the node's parts, or its failure, with what was done or why.
  void restarted(const std::string & detail, int64_t now_ns);

  // The first zero command after a restart.
  void commands_resumed(int64_t now_ns);

  std::vector<rover_can_bus::LoggedEvent> recent() const {return log_.recent();}

private:
  rover_can_bus::EventLog log_;
  bool heartbeat_told_ = false;
  bool ready_ = false;
  std::string reason_;
  bool brake_ = false;
};

}  // namespace rover_can_boards
