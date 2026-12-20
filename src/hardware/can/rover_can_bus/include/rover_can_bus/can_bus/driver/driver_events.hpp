// What the driver tells about itself while it runs: one event at a time, with its source.
#pragma once

#include <functional>
#include <string>
#include <utility>

namespace rover_can_bus
{

// The part of the driver that an event comes from, so a logger of its own can take it.
enum class EventSource
{
  kLink,      // the bus going away and coming back
  kRx,        // the receive thread
  kTx,        // the send thread
  kWatchdog   // a silent command
};

struct DriverEvent
{
  EventSource source = EventSource::kLink;
  int board = -1;  // node id of the board it is about, -1: none
  std::string text;
};

// Called from any thread of the driver, so it must be quick and must not wait for the threads.
using EventHandler = std::function<void(const DriverEvent &)>;

// Hands the events of the driver parts to one handler.
//
// Example (inside Driver):
//   const DriverEvents events([](const DriverEvent & event) {remember(event.text);});
//   events.post(EventSource::kLink, -1, "bus lost");
class DriverEvents
{
public:
  explicit DriverEvents(EventHandler handler = nullptr)
  : handler_(std::move(handler)) {}

  void post(EventSource source, int board, const std::string & text) const
  {
    if (handler_) {
      handler_(DriverEvent{source, board, text});
    }
  }

private:
  const EventHandler handler_;
};

}  // namespace rover_can_bus
