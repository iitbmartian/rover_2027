// The rules of the data frames of one board class, as boards.yaml gives them: the frames and, in
// each, the fields that fill a state message field (rx) or are read from a command message field
// (tx). Plain data.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_boards
{

// One field of a frame. `name` is the message field it fills or reads; a field with a counter or a
// constant belongs to the frame alone.
//
// Example (motor 1's duty of a wheel, int16, raw 1000 at 1.0):
//   FieldRule duty;
//   duty.name = "motor1.duty";
//   duty.field.type = rover_can_bus::codec::Type::kInt16;
//   duty.full = 1000.0;
struct FieldRule
{
  std::string name;
  rover_can_bus::codec::Field field;  // offset, type and mask; its scale is not used
  double zero = 0.0;                  // rx: the raw value that reads 0
  double scale = 1.0;                 // rx: value = (raw - zero) * scale; tx: raw = value / scale
  std::optional<double> full;         // tx: raw = value * full (replaces scale)
  std::optional<double> invalid;      // rx: the raw value that means unknown
  std::optional<double> range;        // rx: the value wraps at this number
  std::optional<int> sign_offset;     // tx: a byte for the direction of a value sent as magnitude
  std::optional<std::pair<int, int>> counter;  // tx: first and last, counted per frame sent
  std::optional<double> constant;     // tx: the raw value every frame carries
  std::string unit;
};

// One data frame.
struct FrameRule
{
  std::string name;
  uint8_t type = 0;
  int length = 0;
  std::vector<FieldRule> fields;
  double period = 0.0;                // rx: s between two frames from the board, 0: not periodic
  std::string send_when;              // tx: a bool command field that sends this frame
  std::vector<std::string> unless;    // tx: command fields whose being set holds this frame back
  std::vector<int> safe;              // tx: the bytes of the safe frame, empty: none
  bool at_start = true;               // tx: false: the safe frame only after the frame was used
  std::vector<std::string> cancels;   // tx: frames whose safe frame this one stops
};

}  // namespace rover_can_boards
