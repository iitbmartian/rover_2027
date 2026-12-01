// Wrist and linear base: values to frame bytes and back. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "rover_actuation/codec.hpp"

namespace rover_actuation
{

// One frame: of a board, of a message type, with this many bytes.
struct FrameSpec
{
  uint8_t node_id = 0;
  uint8_t type = 0;
  uint8_t length = 0;
};

struct OutFrame
{
  FrameSpec spec;
  Data data{};
};

struct WristCommandLayout
{
  FrameSpec frame;
  Field vel_l, vel_r;
};

struct WristFeedbackLayout
{
  Field quad_1, quad_2, acs_1, acs_2, up;
  std::array<int, 4> up_bits{3, 2, 1, 0};  // bit of up for each flag
};

struct WristReading
{
  uint8_t quad_1 = 0, quad_2 = 0, acs_1 = 0, acs_2 = 0;
  std::array<bool, 4> up_check{};
};

struct BaseCommandLayout
{
  FrameSpec frame;
  Field velocity;
};

// nullopt when a value is not finite or does not fit its field: nothing must be sent then.
std::optional<OutFrame> wrist_command(
  const WristCommandLayout & layout, double vel_l,
  double vel_r);
std::optional<OutFrame> base_command(const BaseCommandLayout & layout, double velocity);

// nullopt when the frame is too short, or a value does not fit 0..255.
std::optional<WristReading> wrist_reading(
  const WristFeedbackLayout & layout, const Data & data, int length);

// nullopt when the frame is too short or the position is not a finite float32.
std::optional<float> base_position(const Field & position, const Data & data, int length);

}  // namespace rover_actuation
