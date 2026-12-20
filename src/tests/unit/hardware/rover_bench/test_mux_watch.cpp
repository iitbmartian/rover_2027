// MuxWatch: a run ends when its mux stops listening, or its source has not said bench for longer
// than one hold; it is not asked about before the run began or after it ended.
#include <gtest/gtest.h>

#include <string>

#include "rover_bench/runs/mux_watch.hpp"

namespace
{

using rover_bench::MuxWatch;

constexpr double kHold = 0.5;

TEST(MuxWatch, ARunWhoseMuxListensAndSaysBenchGoesOn)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  for (double now = 10.02; now < 20.0; now += 0.02) {
    ASSERT_EQ(watch.check("fr", true, "bench", now), "") << now;
  }
}

TEST(MuxWatch, AMuxThatStopsListeningEndsTheRunAtOnce)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  EXPECT_EQ(watch.check("fr", true, "bench", 10.1), "");
  EXPECT_EQ(watch.check("fr", false, "bench", 10.12), "the command mux of fr stopped listening");
}

TEST(MuxWatch, ASourceThatDoesNotSayBenchEndsTheRunAfterOneHold)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  EXPECT_EQ(watch.check("fr", true, "controls", 10.2), "");  // the first command is on its way
  EXPECT_EQ(watch.check("fr", true, "controls", 10.5), "");
  EXPECT_EQ(
    watch.check("fr", true, "controls", 10.52),
    "the command mux of fr says controls, not bench, for more than 0.5 s");
}

TEST(MuxWatch, ASourceHeardAsBenchRestartsTheHold)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  EXPECT_EQ(watch.check("fr", true, "bench", 10.4), "");
  EXPECT_EQ(watch.check("fr", true, "controls", 10.8), "");  // 0.4 s since bench
  EXPECT_NE(watch.check("fr", true, "controls", 10.95), "");
}

TEST(MuxWatch, ASourceNeverHeardIsNamedAsNothing)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  EXPECT_EQ(
    watch.check("fr", true, "", 11.0),
    "the command mux of fr says nothing, not bench, for more than 0.5 s");
}

TEST(MuxWatch, ABrakeAsSourceEndsTheRunToo)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  EXPECT_NE(watch.check("fr", true, "brake", 11.0), "");
}

TEST(MuxWatch, ABoardWithoutARunIsNotChecked)
{
  MuxWatch watch(kHold);
  EXPECT_EQ(watch.check("fr", false, "", 10.0), "");
  watch.begin("fr", 10.0);
  watch.end("fr");
  EXPECT_EQ(watch.check("fr", false, "", 11.0), "");
}

TEST(MuxWatch, EachBoardHasItsOwnClockAndTheHoldCanChange)
{
  MuxWatch watch(kHold);
  watch.begin("fr", 10.0);
  watch.begin("fl", 10.4);
  EXPECT_NE(watch.check("fr", true, "controls", 10.6), "");
  EXPECT_EQ(watch.check("fl", true, "controls", 10.6), "");
  watch.set_hold(2.0);
  EXPECT_EQ(watch.check("fl", true, "controls", 12.0), "");
  EXPECT_NE(watch.check("fl", true, "controls", 12.5), "");
}

}  // namespace
