// BoardDump: the text of the dump service of a board node.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "rover_can_boards/debug/board_dump.hpp"

namespace
{

using rover_can_boards::BoardDump;
using rover_can_boards::DumpInput;

DumpInput example()
{
  DumpInput input;
  input.node = "fr_board";
  input.board = "fr";
  input.kind = "stm32";
  input.settings = {{"node_id", "1"}, {"trace.direction", "none"}};
  input.report.ready = true;
  input.report.delay = 0.0123;
  input.report.last_age = 0.05;
  input.report.protocol_version = 2;
  input.report.flags = {"restarted", "limit"};
  input.counts.requests_sent = 40;
  input.counts.frames_decoded = 12;
  input.counts.frames_refused = 1;
  input.counts.commands_sent = 7;
  input.counts.commands_refused = 2;
  input.counts.brake_frames_sent = 3;
  input.counts.last_rx_refusal = "motor_state: 3 bytes, needs 8";
  input.counts.last_tx_refusal = "motor1.duty does not fit";
  input.brake = true;
  input.now_ns = 10'000'000'000;
  input.events = {{4'000'000'000, "brake engaged", 1}, {9'000'000'000, "tx refused: x", 3}};
  return input;
}

TEST(BoardDump, NamesTheNodeKindAndBoardOnTheFirstLine)
{
  const std::string text = BoardDump::render(example());
  EXPECT_EQ(text.substr(0, text.find('\n')), "fr_board (stm32), board fr");
}

TEST(BoardDump, ListsTheSettingsInTheOrderGiven)
{
  const std::string text = BoardDump::render(example());
  EXPECT_NE(text.find("settings:\n  node_id 1\n  trace.direction none\n"), std::string::npos);
}

TEST(BoardDump, GivesTheVerdictTimingsAndFlags)
{
  const std::string text = BoardDump::render(example());
  EXPECT_NE(text.find("  verdict ready\n"), std::string::npos);
  EXPECT_NE(text.find("  delay s 0.0123\n"), std::string::npos);
  EXPECT_NE(text.find("  protocol_version 2\n"), std::string::npos);
  EXPECT_NE(text.find("  config_hash none\n"), std::string::npos);
  EXPECT_NE(text.find("  flags restarted,limit\n"), std::string::npos);
}

TEST(BoardDump, GivesTheReasonOfAVerdictThatIsNotReady)
{
  DumpInput input = example();
  input.report.ready = false;
  input.report.reason = "no heartbeat reply yet";
  input.report.delay = std::nan("");
  const std::string text = BoardDump::render(input);
  EXPECT_NE(text.find("  verdict not ready: no heartbeat reply yet\n"), std::string::npos);
  EXPECT_NE(text.find("  delay s none\n"), std::string::npos);
}

TEST(BoardDump, GivesTheCountersTheBrakeAndTheLastRefusals)
{
  const std::string text = BoardDump::render(example());
  EXPECT_NE(text.find("  decoded 12\n  refused 1\n  commands_sent 7\n  commands_refused 2\n"),
    std::string::npos);
  EXPECT_NE(text.find("brake:\n  engaged yes\n  frames_sent 3\n"), std::string::npos);
  EXPECT_NE(text.find("  rx motor_state: 3 bytes, needs 8\n"), std::string::npos);
  EXPECT_NE(text.find("  tx motor1.duty does not fit\n"), std::string::npos);
}

TEST(BoardDump, GivesTheRestartsTheStopFramesAndTheZeroWait)
{
  DumpInput input = example();
  input.counts.restarts = 2;
  input.counts.stop_frames_sent = 5;
  input.waiting_for_zero = true;
  EXPECT_NE(BoardDump::render(input).find(
      "restart:\n  restarts 2\n  frames_sent 5\n  waiting_for_zero yes\n"), std::string::npos);
  input.waiting_for_zero = false;
  EXPECT_NE(BoardDump::render(input).find("  waiting_for_zero no\n"), std::string::npos);
}

TEST(BoardDump, SaysNoneForARefusalThatNeverHappened)
{
  DumpInput input = example();
  input.counts.last_rx_refusal.clear();
  EXPECT_NE(BoardDump::render(input).find("  rx none\n"), std::string::npos);
}

TEST(BoardDump, ShowsTheEventsWithTheirAgeAndRepeats)
{
  const std::string text = BoardDump::render(example());
  EXPECT_NE(text.find("recent events, newest last:\n  6.0 s ago: brake engaged\n"
      "  1.0 s ago: tx refused: x (x3)\n"), std::string::npos);
}

TEST(BoardDump, SaysNoneWithoutEvents)
{
  DumpInput input = example();
  input.events.clear();
  EXPECT_NE(BoardDump::render(input).find("recent events, newest last:\n  none\n"),
    std::string::npos);
}

}  // namespace
