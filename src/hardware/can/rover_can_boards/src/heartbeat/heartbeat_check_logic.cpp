#include "rover_can_boards/heartbeat/heartbeat_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

namespace rover_can_boards
{

namespace codec = rover_can_bus::codec;

namespace
{

constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2g s", value);
  return text;
}

std::string replaced(std::string text, const std::string & value)
{
  const std::string mark = "{value}";
  for (std::size_t at = text.find(mark); at != std::string::npos; at = text.find(mark, at)) {
    text.replace(at, mark.size(), value);
    at += value.size();
  }
  return text;
}

void check_timeout(double seconds_value)
{
  if (!(seconds_value > 0.0 && std::isfinite(seconds_value))) {
    throw std::invalid_argument("heartbeat.timeout: must be above 0");
  }
}

}  // namespace

HeartbeatCheck::HeartbeatCheck(const HeartbeatRules & rules)
: rules_(rules), delay_(kNone)
{
  check_timeout(rules.timeout);
}

void HeartbeatCheck::set_timeout(double seconds_value)
{
  check_timeout(seconds_value);
  rules_.timeout = seconds_value;
}

int64_t HeartbeatCheck::cut(int64_t sum, codec::Type type)
{
  const bool is_unsigned = type == codec::Type::kUint8 || type == codec::Type::kUint16;
  if (!is_unsigned) {
    return sum;
  }
  return sum & ((int64_t{1} << (8 * codec::size_of(type))) - 1);
}

void HeartbeatCheck::request_sent(int64_t sum, double now)
{
  requests_[1] = requests_[0];
  requests_[0] = {true, sum, now};
}

bool HeartbeatCheck::reply(const HeartbeatReply & received, double now)
{
  bool right = received.length_ok;
  double delay = kNone;
  if (right && rules_.answers) {
    const auto sum = received.fields.find("sum");
    right = false;
    if (sum != received.fields.end()) {
      for (const Request & request : requests_) {
        if (request.valid && cut(request.sum, rules_.sum_type) == sum->second) {
          delay = std::max(0.0, now - request.stamp);
          right = true;
          break;
        }
      }
    }
  }
  latest_wrong_ = !right;
  if (!right) {
    ++wrong_;
    return false;
  }
  heard_ = true;
  last_right_ = now;
  fields_ = received.fields;
  if (rules_.answers) {
    delay_ = delay;
  }
  return true;
}

int HeartbeatCheck::status_bit(const std::string & name) const
{
  const auto & names = rules_.status_names;
  const auto found = std::find(names.begin(), names.end(), name);
  return found == names.end() ? -1 : static_cast<int>(found - names.begin());
}

int64_t HeartbeatCheck::field(const std::string & name) const
{
  const auto found = fields_.find(name);
  return found == fields_.end() ? -1 : found->second;
}

std::string HeartbeatCheck::failed_rule() const
{
  for (const ReadyRule & rule : rules_.ready) {
    bool holds = true;
    std::string value;
    if (!rule.field.empty()) {
      const auto found = fields_.find(rule.field);
      holds = found != fields_.end() && found->second == rule.equals;
      value = std::to_string(found == fields_.end() ? -1 : found->second);
    } else {
      const auto state = fields_.find(rules_.status_field);
      const int bit = status_bit(rule.status);
      const bool set = state != fields_.end() && bit >= 0 && ((state->second >> bit) & 1) != 0;
      holds = state != fields_.end() && bit >= 0 && set != rule.clear;
    }
    if (!holds) {
      return replaced(rule.reason, value);
    }
  }
  return "";
}

std::string HeartbeatCheck::not_ready(double now) const
{
  if (!heard_) {
    return latest_wrong_ ? "wrong heartbeat reply" : "no heartbeat reply yet";
  }
  if (now - last_right_ > rules_.timeout) {
    return (latest_wrong_ ? "wrong heartbeat reply for more than " :
           "no heartbeat for more than ") + seconds(rules_.timeout);
  }
  return failed_rule();
}

HeartbeatReport HeartbeatCheck::report(double now) const
{
  HeartbeatReport out;
  out.reason = not_ready(now);
  out.ready = out.reason.empty();
  out.delay = delay_;
  out.last_age = heard_ ? now - last_right_ : kNone;
  out.wrong_replies = wrong_;
  if (!heard_) {
    return out;
  }
  out.protocol_version = field("protocol_version");
  out.config_hash = field("config_hash");
  const auto state = fields_.find(rules_.status_field);
  if (state != fields_.end()) {
    const int restarted = status_bit("restarted");
    if (restarted >= 0) {
      out.restarted = static_cast<int>((state->second >> restarted) & 1);
    }
    for (std::size_t bit = 0; bit < rules_.status_names.size(); ++bit) {
      // a bit without a name is not used by the board
      if (((state->second >> bit) & 1) != 0 && !rules_.status_names[bit].empty()) {
        out.flags.push_back(rules_.status_names[bit]);
      }
    }
  }
  return out;
}

}  // namespace rover_can_boards
