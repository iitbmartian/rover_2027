// BoardBeats: the heartbeat verdicts of the board nodes put into a health reading.
#include <gtest/gtest.h>

#include <string>

#include "rover_can_bus/can_supervisor/collectors/boards/board_beats.hpp"

namespace
{

using rover_can_bus::supervisor::BoardBeat;
using rover_can_bus::supervisor::BoardBeats;
using rover_can_bus::supervisor::BoardReading;
using rover_can_bus::supervisor::HealthReading;

HealthReading reading(const std::string & state)
{
  HealthReading found;
  BoardReading fr;
  fr.name = "fr";
  fr.state = state;
  fr.reason = "frames arriving";
  BoardReading fl;
  fl.name = "fl";
  fl.state = "healthy";
  found.boards = {fr, fl};
  return found;
}

TEST(BoardBeats, a_board_whose_frames_arrive_but_whose_heartbeat_is_not_ready_is_unhealthy)
{
  BoardBeats beats;
  beats.take("fr", {false, "no heartbeat for more than 0.2 s", -1.0});
  const auto judged = beats.apply(reading("healthy"));
  EXPECT_EQ(judged.boards[0].state, "unhealthy");
  EXPECT_EQ(judged.boards[0].reason, "no heartbeat for more than 0.2 s");
  EXPECT_EQ(judged.boards[1].state, "healthy");
}

TEST(BoardBeats, a_ready_board_keeps_its_state_and_gets_the_delay)
{
  BoardBeats beats;
  beats.take("fr", {true, "", 0.004});
  const auto judged = beats.apply(reading("healthy"));
  EXPECT_EQ(judged.boards[0].state, "healthy");
  EXPECT_DOUBLE_EQ(judged.boards[0].heartbeat_delay, 0.004);
  EXPECT_DOUBLE_EQ(judged.boards[1].heartbeat_delay, -1.0);
}

TEST(BoardBeats, a_board_that_is_lost_stopped_or_unknown_stays_as_the_manager_says)
{
  BoardBeats beats;
  beats.take("fr", {false, "no heartbeat reply yet", -1.0});
  for (const char * state : {"lost", "stopped", "unknown"}) {
    EXPECT_EQ(beats.apply(reading(state)).boards[0].state, state);
    EXPECT_EQ(beats.apply(reading(state)).boards[0].reason, "frames arriving");
  }
}

TEST(BoardBeats, the_newest_verdict_counts_and_clear_forgets_them)
{
  BoardBeats beats;
  beats.take("fr", {false, "wrong heartbeat reply", -1.0});
  beats.take("fr", {true, "", 0.002});
  EXPECT_EQ(beats.apply(reading("healthy")).boards[0].state, "healthy");
  beats.take("fr", {false, "wrong heartbeat reply", -1.0});
  beats.clear();
  EXPECT_EQ(beats.apply(reading("healthy")).boards[0].state, "healthy");
}

}  // namespace
