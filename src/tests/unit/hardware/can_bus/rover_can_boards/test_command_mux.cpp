// CommandMux: the brake is above everything, a fresh Bench command wins over the controls, and a
// stale one hands the board back.
#include <gtest/gtest.h>

#include "rover_can_boards/mux/command_mux.hpp"

namespace
{

using rover_can_boards::CommandMux;
using rover_can_boards::CommandSource;
using rover_can_boards::MuxAnswer;

constexpr double kHold = 0.5;  // s
constexpr bool kMoves = false;  // a command that is not zero
constexpr bool kZero = true;

TEST(CommandMux, NothingHeardYetIsNone)
{
  CommandMux mux(kHold);
  EXPECT_EQ(mux.source(0.0), CommandSource::kNone);
  EXPECT_EQ(mux.source(10.0), CommandSource::kNone);
}

TEST(CommandMux, ControlsAloneAreForwarded)
{
  CommandMux mux(kHold);
  EXPECT_EQ(mux.on_controls(1.0, kMoves), MuxAnswer::kForward);
  EXPECT_EQ(mux.source(1.0), CommandSource::kControls);
  EXPECT_EQ(mux.on_controls(5.0, kMoves), MuxAnswer::kForward);
  EXPECT_EQ(mux.source(5.0), CommandSource::kControls);
}

TEST(CommandMux, AFreshBenchCommandWins)
{
  CommandMux mux(kHold);
  mux.on_controls(1.0, kMoves);
  EXPECT_EQ(mux.on_bench(1.1, kMoves), MuxAnswer::kForward);
  EXPECT_EQ(mux.source(1.2), CommandSource::kBench);
}

TEST(CommandMux, ControlsAreDroppedWhileTheBenchHoldsTheBoard)
{
  CommandMux mux(kHold);
  mux.on_bench(1.0, kMoves);
  EXPECT_EQ(mux.on_controls(1.2, kMoves), MuxAnswer::kDrop);
  EXPECT_EQ(mux.on_controls(1.49, kMoves), MuxAnswer::kDrop);
  EXPECT_EQ(mux.source(1.49), CommandSource::kBench);
}

TEST(CommandMux, AStaleBenchHandsBackAfterTheHold)
{
  CommandMux mux(kHold);
  mux.on_bench(1.0, kMoves);
  EXPECT_EQ(mux.source(1.0 + kHold + 0.01), CommandSource::kNone);
  EXPECT_EQ(mux.on_controls(1.6, kMoves), MuxAnswer::kForward);
  EXPECT_EQ(mux.source(1.6), CommandSource::kControls);
}

TEST(CommandMux, AStaleBenchHandsBackToControlsHeardBefore)
{
  CommandMux mux(kHold);
  mux.on_controls(0.9, kMoves);
  mux.on_bench(1.0, kMoves);
  EXPECT_EQ(mux.source(1.6), CommandSource::kControls);
}

TEST(CommandMux, ZerosThenQuietHandBack)
{
  CommandMux mux(kHold);
  mux.on_controls(0.0, kMoves);
  for (double t = 1.0; t < 2.0; t += 0.1) {
    EXPECT_EQ(mux.on_bench(t, kMoves), MuxAnswer::kForward);  // the last of them are the zeros of the stop
  }
  EXPECT_EQ(mux.source(2.0), CommandSource::kBench);
  EXPECT_EQ(mux.on_controls(2.0, kMoves), MuxAnswer::kDrop);
  EXPECT_EQ(mux.source(2.0 + kHold), CommandSource::kControls);
  EXPECT_EQ(mux.on_controls(2.0 + kHold, kMoves), MuxAnswer::kForward);
}

TEST(CommandMux, TheBrakeAnswersTheControlsAndTheBenchWithTheStop)
{
  CommandMux mux(kHold);
  mux.on_controls(0.9, kMoves);
  mux.on_bench(1.0, kMoves);
  EXPECT_TRUE(mux.on_brake(true));
  EXPECT_EQ(mux.source(1.0), CommandSource::kBrake);
  EXPECT_EQ(mux.on_bench(1.1, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.on_controls(1.2, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.on_controls(9.0, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.source(9.0), CommandSource::kBrake);
}

TEST(CommandMux, TheBrakeEngagesOnceUntilItIsReleased)
{
  CommandMux mux(kHold);
  EXPECT_FALSE(mux.on_brake(false));
  EXPECT_TRUE(mux.on_brake(true));
  EXPECT_FALSE(mux.on_brake(true));  // told again: the stop already went out
  EXPECT_FALSE(mux.on_brake(false));
  EXPECT_TRUE(mux.on_brake(true));
}

TEST(CommandMux, AReleaseGivesTheBoardBack)
{
  CommandMux mux(kHold);
  mux.on_brake(true);
  EXPECT_EQ(mux.on_controls(1.0, kMoves), MuxAnswer::kStop);
  mux.on_brake(false);
  EXPECT_EQ(mux.source(1.0), CommandSource::kControls);
  EXPECT_EQ(mux.on_controls(1.1, kMoves), MuxAnswer::kForward);
}

TEST(CommandMux, ANewHoldActsOnTheBenchCommandThatHoldsNow)
{
  CommandMux mux(kHold);
  mux.on_controls(0.9, kMoves);
  mux.on_bench(1.0, kMoves);
  mux.set_hold(2.0);
  EXPECT_EQ(mux.source(1.0 + kHold), CommandSource::kBench);
  EXPECT_EQ(mux.on_controls(2.9, kMoves), MuxAnswer::kDrop);
  mux.set_hold(0.1);
  EXPECT_EQ(mux.source(1.2), CommandSource::kControls);
  EXPECT_EQ(mux.on_controls(1.2, kMoves), MuxAnswer::kForward);
}

TEST(CommandMux, AfterARestartOnlyAZeroLetsCommandsPassAgain)
{
  CommandMux mux(kHold);
  mux.wait_for_zero();
  EXPECT_EQ(mux.on_controls(1.0, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.on_controls(1.1, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.on_controls(1.2, kZero), MuxAnswer::kForward);
  EXPECT_EQ(mux.on_controls(1.3, kMoves), MuxAnswer::kForward);
}

TEST(CommandMux, TheBenchWaitsForAZeroToo)
{
  CommandMux mux(kHold);
  mux.wait_for_zero();
  EXPECT_EQ(mux.on_bench(1.0, kMoves), MuxAnswer::kStop);
  EXPECT_EQ(mux.on_bench(1.1, kZero), MuxAnswer::kForward);
  EXPECT_EQ(mux.on_bench(1.2, kMoves), MuxAnswer::kForward);
}

TEST(CommandMux, AZeroOfTheControlsThatTheBenchDropsDoesNotEndTheWait)
{
  CommandMux mux(kHold);
  mux.on_bench(1.0, kMoves);
  mux.wait_for_zero();
  EXPECT_EQ(mux.on_controls(1.1, kZero), MuxAnswer::kDrop);
  EXPECT_EQ(mux.on_bench(1.2, kMoves), MuxAnswer::kStop);
}

TEST(CommandMux, AZeroUnderTheBrakeDoesNotEndTheWait)
{
  CommandMux mux(kHold);
  mux.wait_for_zero();
  mux.on_brake(true);
  EXPECT_EQ(mux.on_controls(1.0, kZero), MuxAnswer::kStop);
  mux.on_brake(false);
  EXPECT_EQ(mux.on_controls(1.1, kMoves), MuxAnswer::kStop);
}

TEST(CommandMux, TheSourcesHaveTheNamesOfTheTopic)
{
  EXPECT_EQ(rover_can_boards::source_name(CommandSource::kBrake), "brake");
  EXPECT_EQ(rover_can_boards::source_name(CommandSource::kBench), "bench");
  EXPECT_EQ(rover_can_boards::source_name(CommandSource::kControls), "controls");
  EXPECT_EQ(rover_can_boards::source_name(CommandSource::kNone), "none");
}

}  // namespace
