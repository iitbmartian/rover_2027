// What the manager takes from the diagnostics of the driver and of the decoder nodes. Needs the
// diagnostic message types, nothing is published.
#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

namespace rover_can_bus
{

// The driver's last diagnostics, as plain values.
struct DriverView
{
  std::string status;  // its message
  bool bus_off = false;
  uint64_t kernel_dropped = 0;
  uint64_t replaced = 0;
  uint64_t send_failed = 0;
  uint64_t refused = 0;
  uint64_t adapter_lost = 0;
  // Only a running driver says whether it is connected, one that failed reports an error.
  bool stack_stopped = false;
  bool has_gate = false;             // the report lists the stopped boards (maybe none)
  std::set<std::string> stopped;     // the boards the driver's gate holds back
};

// Reads the diagnostics of the driver.
//
// Example:
//   const DriverView view = DriverReport::parse(status);
//   if (view.has_gate) {controller.report_gate(view.stopped);}
class DriverReport
{
public:
  static DriverView parse(const diagnostic_msgs::msg::DiagnosticStatus & status);
};

// What the other nodes say about each board: its sensor and its actuator node both report it, the
// newest of each is kept.
//
// Example:
//   DecoderNotes notes;
//   notes.note("fr", "can_decoder", "ok", 0, steady_now());
//   const std::string text = notes.text("fr", steady_now(), 2.0);  // "can_decoder: ok"
class DecoderNotes
{
public:
  void note(
    const std::string & board, const std::string & name, const std::string & message, int level,
    double time);

  // What the board's nodes say that is not older than max_age seconds, worst level first:
  // "<name>: <message>", joined with "; ". Equal levels stay in name order.
  std::string text(const std::string & board, double time, double max_age) const;

private:
  struct Said
  {
    std::string message;
    int level = 0;
    double time = 0.0;
  };
  std::map<std::string, std::map<std::string, Said>> said_;  // board -> status name
};

}  // namespace rover_can_bus
