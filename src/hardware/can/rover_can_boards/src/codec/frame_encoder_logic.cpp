#include "rover_can_boards/codec/frame_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_boards
{

namespace codec = rover_can_bus::codec;

namespace
{

bool reads_command(const FieldRule & item)
{
  return !item.counter && !item.constant;
}

// The raw number of a value, before the type rounds it.
double raw_of(const FieldRule & item, double value)
{
  return item.full ? value * *item.full : value / item.scale;
}

// False when the value does not fit its field.
bool write_field(codec::Data & data, const FieldRule & item, double raw, bool magnitude)
{
  codec::Field plain = item.field;
  plain.scale = 1.0;
  if (!magnitude) {
    return codec::encode(data, plain, raw);
  }
  if (!codec::encode(data, plain, std::abs(raw))) {
    return false;
  }
  data[static_cast<std::size_t>(*item.sign_offset)] = std::round(raw) > 0.0 ? 1 : 0;
  return true;
}

// How many command values a frame reads, how many of them are set, how many are other than 0, and
// how many of the set ones are duties.
struct Reading
{
  std::size_t read = 0;
  std::size_t set = 0;
  std::size_t moving = 0;
  std::size_t duties = 0;

  // A stop: nothing moves, and either a value is missing (a servo) or every value is a duty.
  bool only_zeros() const {return moving == 0 && (set < read || (set == duties && set > 0));}
};

Reading reading_of(const FrameRule & rule, const FrameEncoder::Lookup & value)
{
  Reading found;
  for (const FieldRule & item : rule.fields) {
    if (!reads_command(item)) {
      continue;
    }
    const auto number = value(item.name);
    ++found.read;
    found.set += number ? 1 : 0;
    found.moving += number && *number != 0.0 ? 1 : 0;
    found.duties += number && item.unit == "duty" ? 1 : 0;
  }
  return found;
}

}  // namespace

FrameEncoder::FrameEncoder(std::vector<FrameRule> rules)
: rules_(std::move(rules)), counters_(rules_.size(), 0)
{
  for (std::size_t i = 0; i < rules_.size(); ++i) {
    for (const FieldRule & item : rules_[i].fields) {
      if (item.counter) {
        counters_[i] = item.counter->first;
      }
    }
  }
}

Encoding FrameEncoder::encode(const Lookup & value)
{
  Encoding out;
  std::vector<int> next = counters_;
  for (std::size_t i = 0; i < rules_.size(); ++i) {
    const FrameRule & rule = rules_[i];
    bool held_back = false;
    for (const std::string & name : rule.unless) {
      held_back = held_back || value(name).has_value();
    }
    if (held_back) {
      continue;
    }
    EncodedFrame frame;
    frame.name = rule.name;
    frame.type = rule.type;
    frame.length = static_cast<uint8_t>(rule.length);
    if (!rule.send_when.empty()) {
      const auto flag = value(rule.send_when);
      if (flag && *flag != 0.0) {
        out.frames.push_back(frame);
      }
      continue;
    }
    const Reading values = reading_of(rule, value);
    if (values.set == 0) {
      continue;
    }
    if (values.only_zeros() && !rule.safe.empty()) {
      std::copy(rule.safe.begin(), rule.safe.end(), frame.data.begin());
      out.frames.push_back(frame);
      continue;
    }
    for (const FieldRule & item : rule.fields) {
      std::optional<double> number;
      if (item.counter) {
        number = next[i];
        next[i] = next[i] >= item.counter->second ? item.counter->first : next[i] + 1;
      } else if (item.constant) {
        number = *item.constant;
      } else {
        number = value(item.name);
        if (!number) {
          out.frames.clear();
          out.refusal = rule.name + ": " + item.name + " is not set, " +
            std::to_string(values.set) + " of " + std::to_string(values.read) + " values are";
          return out;
        }
      }
      const double raw = reads_command(item) ? raw_of(item, *number) : *number;
      if (!write_field(frame.data, item, raw, item.sign_offset.has_value())) {
        out.frames.clear();
        out.refusal = rule.name + ": " + item.name + " " + std::to_string(*number) +
          " does not fit the frame";
        return out;
      }
    }
    out.frames.push_back(frame);
  }
  counters_ = next;
  return out;
}

}  // namespace rover_can_boards
