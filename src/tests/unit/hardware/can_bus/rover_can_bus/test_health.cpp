// The health and counting logic on a clock of its own.
#include <gtest/gtest.h>

#include <functional>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_manager/health/board_lines.hpp"
#include "rover_can_bus/can_manager/health/bus_monitor.hpp"

namespace
{

using rover_can_bus::BoardSpec;
using rover_can_bus::BusMonitor;
using rover_can_bus::Frame;
using rover_can_bus::Health;
using rover_can_bus::HealthChange;
using rover_can_bus::MonitorOptions;

constexpr int kShift = 5;
constexpr std::size_t kWheel = 0;
constexpr std::size_t kAxis = 1;
constexpr std::size_t kWrist = 2;

MonitorOptions options()
{
  return {5, 500000, 1.1, 3};
}

BoardSpec wheel()
{
  return {"fr", 1,
    {{"motor", 0, 8, false}, {"reply", 6, 2, false}, {"drive", 8, 2, true}, {"beat", 2, 2, true}},
    "reply", "beat", 0.5, 1.0};
}

BoardSpec axis()
{
  return {"elbow", 7, {{"heartbeat", 1, 6, false}, {"input_vel", 13, 8, true}},
    "heartbeat", "", 0.5, 1.0};
}

BoardSpec wrist()
{
  return {"wrist", 5, {{"feedback", 1, 5, false}, {"velocity", 0, 8, true}}, "", "", 0.5, 1.0};
}

Frame frame(int node, int type, std::initializer_list<int> data, int64_t stamp_ns = 0)
{
  Frame f;
  f.id = rover_can_bus::make_id(static_cast<uint8_t>(node), static_cast<uint8_t>(type), kShift);
  for (const int byte : data) {
    f.data[f.length++] = static_cast<uint8_t>(byte);
  }
  f.stamp_ns = stamp_ns;
  return f;
}

Frame zeros(int node, int type, int length)
{
  Frame f = frame(node, type, {});
  f.length = static_cast<uint8_t>(length);
  return f;
}

class Monitored : public ::testing::Test
{
protected:
  BusMonitor monitor{options(), {wheel(), axis(), wrist()}, 0.0};
  double now = 0.0;
  std::vector<HealthChange> changes;

  Health health(std::size_t board) const {return monitor.boards()[board].health;}
  const std::string & reason(std::size_t board) const {return monitor.boards()[board].reason;}

  void judge()
  {
    for (const auto & change : monitor.evaluate(now)) {
      changes.push_back(change);
    }
  }

  // Time goes on in steps of 10 ms, judged each time. every() is called each 100 ms.
  void run(double seconds, const std::function<void()> & every = {})
  {
    for (int i = 0; i < static_cast<int>(seconds * 100 + 0.5); ++i) {
      if (every && i % 10 == 0) {
        every();
      }
      now += 0.01;
      judge();
    }
  }

  // The host's heartbeat and the wheel's reply to it.
  void exchange(int a = 3, int b = 4, int answer = -1)
  {
    const int sum = answer < 0 ? a + b : answer;
    monitor.frame(frame(1, 2, {a, b}, 1000000000), now);
    monitor.frame(frame(1, 6, {sum & 255, sum >> 8}, 1002000000), now);
  }

  void beat_axis() {monitor.frame(zeros(7, 1, 8), now);}
  void feed_wrist() {monitor.frame(zeros(5, 1, 5), now);}
};

TEST_F(Monitored, UnknownAtStartThenLostWhenNeverHeard)
{
  run(0.9);
  for (const auto board : {kWheel, kAxis, kWrist}) {
    EXPECT_EQ(health(board), Health::kUnknown);
  }
  run(0.2);
  for (const auto board : {kWheel, kAxis, kWrist}) {
    EXPECT_EQ(health(board), Health::kLost);
    EXPECT_NE(reason(board).find("never heard"), std::string::npos) << reason(board);
  }
  EXPECT_EQ(changes.size(), 3u);
}

TEST_F(Monitored, HealthyOnlyAfterSeveralGoodHeartbeats)
{
  exchange();
  judge();
  run(0.1);
  exchange();
  judge();
  EXPECT_EQ(health(kWheel), Health::kUnknown);
  run(0.1);
  exchange(200, 201);  // the sum needs both bytes of the reply
  judge();
  EXPECT_EQ(health(kWheel), Health::kHealthy);
  EXPECT_NEAR(monitor.boards()[kWheel].heartbeat_delay, 0.002, 1e-9);
}

TEST_F(Monitored, UnhealthyOnAMissingHeartbeatWhileFramesGoOn)
{
  run(0.5, [this]() {exchange();});
  ASSERT_EQ(health(kWheel), Health::kHealthy);
  run(
    1.0, [this]() {
      monitor.frame(zeros(1, 0, 8), now);
      monitor.frame(frame(1, 2, {1, 1}), now);
    });
  EXPECT_EQ(health(kWheel), Health::kUnhealthy);
  EXPECT_NE(reason(kWheel).find("no heartbeat"), std::string::npos) << reason(kWheel);
  // back: not at the first good one
  exchange();
  judge();
  EXPECT_EQ(health(kWheel), Health::kUnhealthy);
  run(0.3, [this]() {exchange();});
  EXPECT_EQ(health(kWheel), Health::kHealthy);
}

TEST_F(Monitored, SaysWhenNoHeartbeatIsSentToTheBoard)
{
  run(1.0, [this]() {monitor.frame(zeros(1, 0, 8), now);});
  EXPECT_EQ(health(kWheel), Health::kUnhealthy);
  EXPECT_NE(reason(kWheel).find("none is being sent"), std::string::npos) << reason(kWheel);
}

TEST_F(Monitored, WrongRepliesDoNotCount)
{
  run(0.5, [this]() {exchange();});
  run(0.3, [this]() {exchange(3, 4, 99);});
  // only a missing heartbeat counts, after the timeout
  EXPECT_EQ(health(kWheel), Health::kHealthy);
  run(0.5, [this]() {exchange(3, 4, 99);});
  EXPECT_EQ(health(kWheel), Health::kUnhealthy);
  EXPECT_NE(reason(kWheel).find("wrong heartbeat"), std::string::npos) << reason(kWheel);
  EXPECT_GE(monitor.boards()[kWheel].wrong_heartbeats, 8u);
}

TEST_F(Monitored, AReplyMayBeLateByOneHeartbeat)
{
  monitor.frame(frame(1, 2, {1, 2}), now);
  monitor.frame(frame(1, 2, {5, 6}), now);
  monitor.frame(frame(1, 6, {3, 0}), now);
  EXPECT_EQ(monitor.boards()[kWheel].wrong_heartbeats, 0u);
  monitor.frame(frame(1, 2, {7, 8}), now);
  monitor.frame(frame(1, 6, {3, 0}), now);  // two behind
  EXPECT_EQ(monitor.boards()[kWheel].wrong_heartbeats, 1u);
}

TEST_F(Monitored, LostWhenNothingArrivesAndBackAfterAFew)
{
  run(0.5, [this]() {exchange(); beat_axis(); feed_wrist();});
  run(0.7);
  // the heartbeat is missed before the board is lost
  EXPECT_EQ(health(kWheel), Health::kUnhealthy);
  EXPECT_EQ(health(kWrist), Health::kHealthy);
  run(0.5);
  for (const auto board : {kWheel, kAxis, kWrist}) {
    EXPECT_EQ(health(board), Health::kLost);
  }
  changes.clear();
  run(0.5, [this]() {exchange(); beat_axis(); feed_wrist();});
  for (const auto board : {kWheel, kAxis, kWrist}) {
    EXPECT_EQ(health(board), Health::kHealthy);
  }
  EXPECT_EQ(changes.size(), 3u);  // straight from lost to healthy
}

TEST_F(Monitored, ABoardWithoutAHeartbeatIsNeverUnhealthy)
{
  run(3.0, [this, n = 0]() mutable {if (n++ % 8 == 0) {feed_wrist();}});  // every 0.8 s
  EXPECT_EQ(health(kWrist), Health::kHealthy);
  for (const auto & change : changes) {
    EXPECT_FALSE(change.board == kWrist && change.to == Health::kUnhealthy);
  }
}

TEST_F(Monitored, AShortHeartbeatIsNone)
{
  run(1.0, [this]() {monitor.frame(zeros(7, 1, 5), now);});
  EXPECT_EQ(health(kAxis), Health::kUnhealthy);
  EXPECT_EQ(monitor.boards()[kAxis].wrong_lengths, 10u);
}

TEST_F(Monitored, AStoppedBoardIsNotJudgedAndStartsAsUnknown)
{
  run(0.5, [this]() {beat_axis();});
  monitor.set_stopped(kAxis, true);
  judge();
  EXPECT_EQ(health(kAxis), Health::kStopped);
  run(2.0, [this]() {beat_axis();});
  EXPECT_EQ(health(kAxis), Health::kStopped);
  monitor.set_stopped(kAxis, false);
  judge();
  EXPECT_EQ(health(kAxis), Health::kUnknown);
  run(0.1, [this]() {beat_axis();});
  EXPECT_EQ(health(kAxis), Health::kUnknown);
  run(0.3, [this]() {beat_axis();});
  EXPECT_EQ(health(kAxis), Health::kHealthy);
}

TEST_F(Monitored, CountsEachDirectionAndType)
{
  monitor.frame(zeros(1, 0, 8), 0.1);
  monitor.frame(zeros(1, 0, 8), 0.4);
  monitor.frame(zeros(1, 8, 2), 0.5);  // sent
  monitor.frame(zeros(1, 8, 3), 0.6);  // sent, wrong length
  monitor.frame(zeros(1, 0, 7), 0.9);  // short
  monitor.frame(zeros(1, 30, 1), 0.95);  // a type not listed
  monitor.frame(zeros(20, 1, 4), 0.95);  // no such board
  monitor.roll(1.0);
  const auto & board = monitor.boards()[kWheel];
  EXPECT_EQ(board.rx.frames, 4u);
  EXPECT_EQ(board.rx.bytes, 24u);
  EXPECT_EQ(board.tx.frames, 2u);
  EXPECT_EQ(board.tx.bytes, 5u);
  EXPECT_DOUBLE_EQ(board.rx.rate, 4.0);
  EXPECT_EQ(board.tx.recent_bytes, 5u);
  EXPECT_NEAR(board.rx.longest_gap, 0.5, 1e-9);
  EXPECT_EQ(board.wrong_lengths, 2u);
  EXPECT_EQ(board.unknown_types, 1u);
  ASSERT_EQ(board.types.size(), 5u);
  EXPECT_EQ(board.types[0].tally.frames, 3u);
  EXPECT_EQ(board.types[2].tally.frames, 2u);
  EXPECT_EQ(board.types[4].type.name, "unknown");
  EXPECT_EQ(monitor.bus().frames, 7u);
  EXPECT_EQ(monitor.bus().unknown_ids, 1u);
  EXPECT_EQ(monitor.bus().unknown_can_ids.count(20 << kShift | 1), 1u);
  // 7 frames of 47 bits and 8 per byte, a tenth added, in 1 s at 500 kbit/s
  EXPECT_NEAR(monitor.bus().load, (7 * 47 + 8 * 33) * 1.1 / 500000, 1e-9);

  monitor.roll(2.0);
  EXPECT_DOUBLE_EQ(board.rx.rate, 0.0);
  monitor.reset_counts();
  EXPECT_EQ(board.rx.frames, 0u);
  EXPECT_EQ(board.unknown_types, 0u);
  EXPECT_EQ(monitor.bus().unknown_ids, 0u);
  EXPECT_DOUBLE_EQ(board.rx.last, 0.95);  // the health still rests on it
}

TEST_F(Monitored, ResettingCountersKeepsTheHealth)
{
  run(0.5, [this]() {exchange();});
  monitor.reset_counts();
  run(0.1, [this]() {exchange();});
  EXPECT_EQ(health(kWheel), Health::kHealthy);
}

TEST_F(Monitored, StatusLinesNameTheWantedBoards)
{
  const std::string text = rover_can_bus::board_lines(monitor, {"wrist"}, 0.0);
  EXPECT_NE(text.find("wrist"), std::string::npos);
  EXPECT_EQ(text.find("elbow"), std::string::npos);
}

TEST(Heartbeats, AOneByteReplyHoldsTheLowByteOfTheSum)
{
  // request type 0, reply type 1 of one byte, as other board firmware does
  const BoardSpec board{"link", 9, {{"ask", 0, 2, true}, {"answer", 1, 1, false}},
    "answer", "ask", 0.5, 1.0};
  BusMonitor monitor(options(), {board}, 0.0);
  monitor.frame(frame(9, 0, {200, 100}), 0.0);
  monitor.frame(frame(9, 1, {44}), 0.0);
  EXPECT_EQ(monitor.boards()[0].wrong_heartbeats, 0u);
  monitor.frame(frame(9, 1, {45}), 0.0);
  EXPECT_EQ(monitor.boards()[0].wrong_heartbeats, 1u);
}

TEST(Directions, ATypeListedBothWaysIsToldByItsLength)
{
  for (const bool sent_first : {false, true}) {
    BoardSpec board{"fr", 1, {{"status", 3, 4, false}, {"ask", 3, 0, true}}, "", "", 0.5, 1.0};
    if (sent_first) {
      std::swap(board.types[0], board.types[1]);
    }
    BusMonitor monitor(options(), {board}, 0.0);
    monitor.frame(zeros(1, 3, 0), 0.1);  // asked
    monitor.frame(zeros(1, 3, 4), 0.2);  // answered
    monitor.frame(zeros(1, 3, 2), 0.3);  // neither: a short answer
    const auto & state = monitor.boards()[0];
    EXPECT_EQ(state.tx.frames, 1u);
    EXPECT_EQ(state.rx.frames, 2u);
    EXPECT_EQ(state.wrong_lengths, 1u);
    EXPECT_EQ(state.unknown_types, 0u);
  }
}

TEST(Setup, BadBoardsAreRefusedByName)
{
  const auto refused = [](std::vector<BoardSpec> boards, const std::string & word) {
      try {
        BusMonitor monitor(options(), boards, 0.0);
        ADD_FAILURE() << "accepted: " << word;
      } catch (const std::invalid_argument & error) {
        EXPECT_NE(std::string(error.what()).find(word), std::string::npos) << error.what();
      }
    };
  refused({}, "devices");
  BoardSpec bad = wheel();
  bad.heartbeat = "nothing";
  refused({bad}, "heartbeat");
  bad = wheel();
  bad.heartbeat_request = "motor";  // received, not sent
  refused({bad}, "heartbeat_request");
  bad = wheel();
  bad.types.push_back({"twice", 0, 1, false});  // received twice
  refused({bad}, "type");
  bad = wheel();
  bad.types.push_back({"echo", 0, 8, true});  // both ways with one length
  refused({bad}, "length");
  bad = wheel();
  bad.silent_after = 0.0;
  refused({bad}, "silent_after");
  bad = axis();
  bad.node_id = 1;
  refused({wheel(), bad}, "node_id");
}

}  // namespace
