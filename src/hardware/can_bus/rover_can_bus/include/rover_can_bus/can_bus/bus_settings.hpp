// The single values of the driver, named as their parameters, and the check of them. No ROS. A bad
// value throws std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus
{

// The single values, named as their parameters. BusParameters fills every one from the parameters
// (configs/can/driver.yaml, buses.yaml and names.yaml); members start at zero or empty.
//
// Example:
//   DriverSettings settings;  // filled from the parameters by BusParameters
//   settings.channel = channel_from_buses_yaml;
//   check_settings(settings);
//   const std::string topic = topic_of(settings.rx_topic, "fr");  // can/fr/rx
struct DriverSettings
{
  std::string channel;
  int64_t bitrate{};              // bit/s
  int64_t restart_ms{};           // 0: no restart after bus-off
  int64_t txqueuelen{};           // frames
  int64_t irq_priority{};         // SCHED_FIFO, 0 leaves it alone
  int64_t id_shift{};             // bits of the message type
  double command_timeout{};       // s
  double reconnect_period{};      // s
  int64_t rx_priority{};          // SCHED_FIFO, 0 is normal priority
  int64_t tx_priority{};
  std::vector<int64_t> rx_cpus;   // receive thread runs on these cpus, empty: not pinned
  std::vector<int64_t> tx_cpus;   // the same for the send thread
  int64_t rx_buffer{};            // bytes
  int64_t rx_batch{};             // frames
  bool rx_timing{};               // time the receive thread, shown in diagnostics (rx.*)
  int64_t rx_depth{};
  int64_t tx_depth{};             // default depth of each board's tx topic, 1: latest wins
  std::string rx_topic;           // {device} is the name of the board
  std::string tx_topic;
  int64_t event_queue{};          // frames
  double silent_after{};          // s
  double diagnostics_rate{};      // Hz
  int64_t diagnostics_depth{};    // history of the diagnostics topic
  double retry_pause{};           // s before a frame is sent again into a full kernel queue
  double retry_for{};             // s a frame is retried before it is given up
  double report_every{};          // s between two warnings about counted failures
  double safe_retry_every{};      // s before a safe frame that was not sent is tried again
  double receive_wait{};          // s one read of the bus waits, so stop() is noticed
  double link_wait{};             // s the receive thread waits for a bus to come back
  double send_tick_min{};         // s, shortest wait of the send thread between two looks
  double send_tick_max{};         // s, longest wait
  double heartbeat_tick{};        // s between looks at the heartbeats that are due
  double warn_period{};           // s between two repeats of the same warning
  double restart_delay{};         // s a changed restart value waits for more changes
  double stats_rate{};            // Hz of the bus_stats topic
  int64_t stats_depth{};          // history of the bus_stats topic
  int64_t event_log_size{};       // events the dump keeps
  std::vector<std::string> trace_boards;  // boards whose frames are logged, empty: none
  std::string trace_direction;    // rx, tx or both
  double trace_throttle{};        // s between two logged frames of a board, 0: every frame
};

void check_settings(const DriverSettings & settings);

// The pattern with {device} replaced by the name.
std::string topic_of(const std::string & pattern, const std::string & device);

}  // namespace rover_can_bus
