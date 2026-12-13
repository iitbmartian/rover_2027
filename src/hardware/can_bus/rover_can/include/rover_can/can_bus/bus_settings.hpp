// The single values of the driver, named as their parameters, and the check of them. No ROS. A bad
// value throws std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can
{

// The single values, named as their parameters. The defaults ask for no real-time priority.
//
// Example:
//   DriverSettings settings;
//   settings.channel = "can1";
//   check_settings(settings);
//   const std::string topic = topic_of(settings.rx_topic, "fr");  // can/fr/rx
struct DriverSettings
{
  std::string channel = "can0";
  int64_t bitrate = 500000;       // bit/s
  int64_t restart_ms = 100;       // 0: no restart after bus-off
  int64_t txqueuelen = 4;         // frames
  int64_t irq_priority = 0;       // SCHED_FIFO, 0 leaves it alone
  int64_t id_shift = 5;           // bits of the message type
  double command_timeout = 0.2;   // s
  double reconnect_period = 0.5;  // s
  int64_t rx_priority = 0;        // SCHED_FIFO, 0 is normal priority
  int64_t tx_priority = 0;
  std::vector<int64_t> rx_cpus;   // receive thread runs on these cpus, empty: not pinned
  std::vector<int64_t> tx_cpus;   // the same for the send thread
  int64_t rx_buffer = 4194304;    // bytes
  int64_t rx_batch = 64;          // frames
  bool rx_timing = true;          // time the receive thread, shown in diagnostics (rx.*)
  int64_t rx_depth = 1000;
  int64_t tx_depth = 1;           // default depth of each board's tx topic, 1: latest wins
  std::string rx_topic = "can/{device}/rx";  // {device} is the name of the board
  std::string tx_topic = "can/{device}/tx";
  int64_t event_queue = 256;      // frames
  double silent_after = 0.5;      // s
  double diagnostics_rate = 2.0;  // Hz
};

void check_settings(const DriverSettings & settings);

// The pattern with {device} replaced by the name.
std::string topic_of(const std::string & pattern, const std::string & device);

}  // namespace rover_can
