// The boards on a bus and what each may be sent, from the specs of the parameters. No ROS. A bad
// value throws std::invalid_argument whose message starts with the parameter name.
#pragma once

#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "rover_can_bus/board_rules/board_specs.hpp"
#include "rover_can_bus/board_rules/send_rules.hpp"

namespace rover_can_bus
{

// What one message of a board may be: how it is queued and how long it is.
struct TxRule
{
  Kind kind;
  uint8_t length;
};

// The boards on the bus and what each may be sent.
//
// Example:
//   const BusMap map(5, {wheel_class}, {DeviceSpec{"fr", 1, "wheel", 1}});
//   const TxRule * rule = map.find(1, 8);  // node 1, type 8: nullptr when not allowed
//   if (rule != nullptr && length == rule->length) {driver.send(frame, rule->kind);}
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

}  // namespace rover_can_bus
