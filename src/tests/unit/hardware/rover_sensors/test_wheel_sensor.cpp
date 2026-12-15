// The values of a wheel board's frames and the flags its replies give.
#include <gtest/gtest.h>

#include <cmath>

#include "rover_sensors/stm32_blackpill/wheel/board_state.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_frame_codec.hpp"

using rover_can_bus::codec::Data;
using rover_can_bus::codec::Message;
using rover_can_bus::codec::Type;
using rover_sensors::BoardState;
using rover_sensors::StateBits;
using rover_sensors::WheelFrameCodec;

// the bit numbers of configs/can/boards.yaml (class wheel) settings.state_bits
constexpr StateBits kBits{0, 1, 2, 3, 4};

TEST(WheelFrame, ValuesAndUnknownMarkers)
{
  const Message sensors{
    4, 8, {{0, Type::kInt16, 0.01}, {2, Type::kInt16, 0.01}, {4, Type::kInt16, 0.001},
      {6, Type::kInt16, 0.0001}}};
  const WheelFrameCodec codec(sensors, {-32768, -32768, -32768, -32768});
  const auto values = codec.read(Data{0x7d, 0x00, 0xce, 0xff, 0x2c, 0x1a, 0x00, 0x80}, 8);
  ASSERT_TRUE(values);
  EXPECT_NEAR((*values)[0], 1.25, 1e-9);
  EXPECT_NEAR((*values)[1], -0.5, 1e-9);
  EXPECT_NEAR((*values)[2], 6.7, 1e-9);
  EXPECT_TRUE(std::isnan((*values)[3]));
  EXPECT_FALSE(codec.read(Data{}, 7));
}

TEST(Board, ReadyOnlyAfterAReplyThatFits)
{
  BoardState board(kBits, 1, 0xbeef);
  EXPECT_EQ(board.flags(), 0);
  board.reply(1, 1, 0xbeef);  // restarted
  EXPECT_EQ(board.flags(), 0);
  board.reply(0, 2, 0xbeef);
  EXPECT_EQ(board.flags(), 0);
  board.reply(0, 1, 0x1234);
  EXPECT_EQ(board.flags(), 0);
  board.reply(0, 1, 0xbeef);
  EXPECT_EQ(board.flags(), BoardState::kReady);
}

TEST(Board, LimitsAndStateBits)
{
  BoardState board(kBits, 1, -1);
  board.reply(0b11000, 1, 7);
  EXPECT_EQ(
    board.flags(), BoardState::kReady | BoardState::kSteerCut | BoardState::kFilterFault);
  board.limit(true, false);
  EXPECT_TRUE(board.flags() & BoardState::kLimitLeft);
  EXPECT_FALSE(board.flags() & BoardState::kLimitRight);
}
