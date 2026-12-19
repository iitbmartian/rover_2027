// BoardLayout: the frames of one board class from configs/can/boards.yaml, as plain data that
// decodes.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_bus::supervisor
{

/// The values of one frame by field name, in field order; none for the unknown marker.
using Decoded = std::vector<std::pair<std::string, std::optional<double>>>;

/// The value of `name` in `decoded`, none when it is absent or unknown.
std::optional<double> value_of(const Decoded & decoded, const std::string & name);

/// One value inside a frame: value = raw * scale, little endian.
struct FieldLayout
{
  std::string name;
  int offset = 0;                    ///< first byte
  codec::Type type = codec::Type::kUint8;
  double scale = 1.0;
  std::string unit;
  std::optional<int64_t> invalid;    ///< raw that means unknown
  std::optional<int64_t> mask;       ///< bits of the raw value that count, integer types only

  /// The value in `data`, none for the unknown marker or a field outside the data.
  std::optional<double> read(const std::vector<uint8_t> & data) const;
};

/// One CAN message of a class: from the board (rx) or to it (tx).
struct FrameLayout
{
  std::string name;
  std::string direction;   ///< rx: from the board, tx: to it
  int64_t type = 0;        ///< in the bus id
  int64_t length = 0;      ///< bytes
  double period = 0.0;     ///< s between frames, 0: not periodic
  std::vector<FieldLayout> fields;

  /// The field of that name, nullptr when there is none.
  const FieldLayout * field(const std::string & name) const;
  /// Every field's value, in field order. The caller checks the length first.
  Decoded decode(const std::vector<uint8_t> & data) const;
};

/// The frames every board of one class exchanges, from boards.yaml (classes.<name>).
/**
 * \code{.cpp}
 * using rover_can_bus::supervisor::FieldLayout;
 * rover_can_bus::supervisor::BoardLayout layout;
 * layout.name = "switch";
 * layout.frames.push_back({"limit", "rx", 10, 2, 0.0, {}});
 * layout.frames[0].fields.push_back(
 *   FieldLayout{"left", 0, rover_can_bus::codec::Type::kUint8, 1.0, "pressed", {}, {}});
 * const auto decoded = layout.frames[0].decode({1, 0});
 * EXPECT_EQ(rover_can_bus::supervisor::value_of(decoded, "left"), 1.0);
 * EXPECT_EQ(layout.frames_to("rx").size(), 1u);
 * \endcode
 */
struct BoardLayout
{
  std::string name;
  std::vector<FrameLayout> frames;     ///< in file order
  std::string heartbeat;               ///< rx frame that shows the board lives, empty: none
  std::optional<int64_t> restarted_bit;  ///< bit of the heartbeat's state field set after a reset

  /// The frame of that name, nullptr when there is none.
  const FrameLayout * frame(const std::string & name) const;
  /// The frames of one direction, rx or tx, in file order.
  std::vector<const FrameLayout *> frames_to(const std::string & direction) const;
};

}  // namespace rover_can_bus::supervisor
