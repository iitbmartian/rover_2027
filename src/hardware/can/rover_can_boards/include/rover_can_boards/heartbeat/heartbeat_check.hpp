// The verdict on a board's heartbeat: replies against requests, delay, status bits, readiness. No
// ROS, time passed in.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_boards
{

// One condition of readiness. A field rule holds when the reply field `field` equals `equals`. A
// status rule holds when the status bit `status` is clear (`clear`) or set. `{value}` in `reason`
// stands for the field's value.
struct ReadyRule
{
  std::string name;
  std::string field;
  int64_t equals = 0;
  std::string status;
  bool clear = true;
  std::string reason;
};

// How a board's replies are judged.
struct HeartbeatRules
{
  bool answers = false;        // true: a reply holds the sum of a request, in its field "sum"
                               // false: the board sends its heartbeat unasked, every one is right
  double timeout = 0.0;        // s a right reply keeps the board alive
  rover_can_bus::codec::Type sum_type = rover_can_bus::codec::Type::kUint16;  // width of the sum
  std::string status_field;    // the reply field that holds the status bits, empty: none
  std::vector<std::string> status_names;  // the name of bit 0, 1, ...
  std::vector<ReadyRule> ready;           // all hold, the first that fails gives the reason
};

// A reply as the node read it: whether it is long enough, and its fields by name as whole numbers.
struct HeartbeatReply
{
  bool length_ok = true;
  std::map<std::string, int64_t> fields;
};

// What the board's health message says.
struct HeartbeatReport
{
  bool ready = false;
  std::string reason;                // empty when ready
  double delay = 0.0;                // s from the request to its reply, NaN: none yet
  double last_age = 0.0;             // s since the newest right reply, NaN: none yet
  uint64_t wrong_replies = 0;
  int restarted = -1;                // 1 set, 0 clear, -1 the board has no such bit or no reply yet
  int64_t protocol_version = -1;     // -1: not reported
  int64_t config_hash = -1;
  std::vector<std::string> flags;    // the status bits that are set, by name
};

// A board with a request answers with the sum of its two numbers, cut to the width of its reply
// field. The two newest sums are kept: a reply may be late by one request. A reply is right when
// its sum is one of them (or, without a request, when it is long enough). The board is ready when
// a right reply is not older than the timeout and every ready rule holds on it.
//
// Example:
//   HeartbeatRules rules;
//   rules.answers = true;
//   rules.timeout = 0.2;
//   HeartbeatCheck check(rules);
//   check.request_sent(7, 0.00);
//   check.reply({true, {{"sum", 7}}}, 0.02);   // true
//   check.report(0.05).ready;                  // true
//   check.report(0.30).reason;                 // "no heartbeat for more than 0.2 s"
class HeartbeatCheck
{
public:
  // Throws std::invalid_argument for a timeout that is not above 0.
  explicit HeartbeatCheck(const HeartbeatRules & rules);

  // A request whose two numbers add up to `sum` went out at `now`.
  void request_sent(int64_t sum, double now);

  // A reply arrived at `now`. True when it is right.
  bool reply(const HeartbeatReply & received, double now);

  HeartbeatReport report(double now) const;

  // The sum as the board can put it into a reply of this type: an unsigned field keeps the low
  // bytes, as the firmware's uint8 or uint16 sum does. Other types hold the whole sum.
  static int64_t cut(int64_t sum, rover_can_bus::codec::Type type);

  // A new timeout, from the next report on. Throws std::invalid_argument when it is not above 0.
  void set_timeout(double seconds);

private:
  struct Request
  {
    bool valid = false;
    int64_t sum = 0;
    double stamp = 0.0;
  };

  std::string not_ready(double now) const;
  std::string failed_rule() const;
  int status_bit(const std::string & name) const;
  int64_t field(const std::string & name) const;

  HeartbeatRules rules_;
  std::array<Request, 2> requests_{};  // newest first
  bool heard_ = false;                 // a right reply arrived
  double last_right_ = 0.0;
  bool latest_wrong_ = false;          // the newest reply was not right
  double delay_ = 0.0;
  uint64_t wrong_ = 0;
  std::map<std::string, int64_t> fields_;  // of the newest right reply
};

}  // namespace rover_can_boards
