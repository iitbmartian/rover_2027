// The rules of configs/can/nodes.yaml and classes/: what may be sent to which board, and which
// values are allowed. No ROS. A bad value throws std::invalid_argument whose message starts with
// the parameter name.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rover_can/tx_queue.hpp"
#include "rover_can/watchdog.hpp"

namespace rover_can
{

// The single values, named as their parameters. The defaults ask for no real-time priority.
struct Settings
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

void check_settings(const Settings & settings);

// The pattern with {device} replaced by the name.
std::string topic_of(const std::string & pattern, const std::string & device);

struct MessageSpec  // class.<class>.<name>
{
  std::string name;
  int64_t type = -1;
  std::string kind;           // command, event, stop
  int64_t length = -1;
  std::vector<int64_t> safe;  // empty: no safe frame
  bool at_start = true;
  std::vector<std::string> cancels = {};  // messages of the same class
};

struct ClassSpec
{
  std::string name;
  std::vector<MessageSpec> tx;
};

struct DeviceSpec  // device.<name>
{
  std::string name;
  int64_t node_id = -1;
  std::string board_class;
  int64_t tx_depth = 1;  // history of its tx topic
};

struct TxRule
{
  Kind kind;
  uint8_t length;
};

// The boards on the bus and what each may be sent.
class BusMap
{
public:
  BusMap(
    int64_t id_shift, const std::vector<ClassSpec> & classes,
    const std::vector<DeviceSpec> & devices);

  // nullptr: this board is not on the bus, or may not be sent this type.
  const TxRule * find(uint8_t node_id, uint8_t type) const;

  const std::vector<SafeRule> & safe_rules() const {return safe_rules_;}
  const std::vector<uint16_t> & node_ids() const {return node_ids_;}  // in the order of the devices
  // as DriverOptions::cancels
  const std::map<uint16_t, std::vector<uint16_t>> & cancels() const {return cancels_;}

private:
  std::map<std::pair<uint8_t, uint8_t>, TxRule> rules_;
  std::vector<SafeRule> safe_rules_;
  std::vector<uint16_t> node_ids_;
  std::map<uint16_t, std::vector<uint16_t>> cancels_;
};

}  // namespace rover_can
