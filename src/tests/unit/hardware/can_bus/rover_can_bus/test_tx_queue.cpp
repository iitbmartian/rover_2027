#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "rover_can_bus/can_bus/queue/tx_queue.hpp"

using rover_can_bus::Frame;
using rover_can_bus::Kind;
using rover_can_bus::TxQueue;
using std::chrono::milliseconds;

namespace
{

Frame frame(uint16_t id, uint8_t value = 0)
{
  Frame f;
  f.id = id;
  f.length = 1;
  f.data[0] = value;
  return f;
}

// "id:value" of everything waiting
std::string drain(TxQueue & queue)
{
  std::string out;
  Frame f;
  while (queue.pop(f, milliseconds(0))) {
    out += std::to_string(f.id) + ":" + std::to_string(f.data[0]) + " ";
  }
  return out;
}

}  // namespace

TEST(TxQueue, StopsThenEventsThenNewestCommands)
{
  TxQueue queue(8, 0);  // each id its own board
  queue.push(frame(1, 1), Kind::kCommand);
  queue.push(frame(2, 1), Kind::kEvent);
  queue.push(frame(1, 2), Kind::kCommand);
  queue.push(frame(2, 2), Kind::kEvent);
  queue.push(frame(3, 0), Kind::kStop);
  EXPECT_TRUE(queue.has_stop());
  EXPECT_EQ(drain(queue), "3:0 2:1 2:2 1:2 ");
  EXPECT_FALSE(queue.has_stop());
}

TEST(TxQueue, StopDropsTheWaitingCommandOfItsId)
{
  TxQueue queue(8, 0);
  queue.push(frame(4, 9), Kind::kCommand);
  queue.push(frame(5, 9), Kind::kCommand);
  queue.push(frame(4, 0), Kind::kStop);
  queue.push(frame(4, 0), Kind::kStop);  // repeated: once is enough
  EXPECT_EQ(drain(queue), "4:0 5:9 ");
}

TEST(TxQueue, FullEventQueueRefuses)
{
  TxQueue queue(2, 5);
  EXPECT_TRUE(queue.push(frame(1), Kind::kEvent));
  EXPECT_TRUE(queue.push(frame(1), Kind::kEvent));
  EXPECT_FALSE(queue.push(frame(1), Kind::kEvent));
  EXPECT_TRUE(queue.push(frame(2), Kind::kCommand));
  EXPECT_TRUE(queue.push(frame(3), Kind::kStop));
}

TEST(TxQueue, BusyLowIdDoesNotStarveOthers)
{
  TxQueue queue(1, 5);
  queue.push(frame(1, 1), Kind::kCommand);
  queue.push(frame(9, 1), Kind::kCommand);
  Frame f;
  ASSERT_TRUE(queue.pop(f, milliseconds(0)));
  EXPECT_EQ(f.id, 1);
  queue.push(frame(1, 2), Kind::kCommand);
  ASSERT_TRUE(queue.pop(f, milliseconds(0)));
  EXPECT_EQ(f.id, 9);
  ASSERT_TRUE(queue.pop(f, milliseconds(0)));
  EXPECT_EQ(f.id, 1);
}

TEST(TxQueue, ClearCommandsKeepsStopsAndEvents)
{
  TxQueue queue(4, 0);
  queue.push(frame(1), Kind::kCommand);
  queue.push(frame(2), Kind::kEvent);
  queue.push(frame(3), Kind::kStop);
  queue.clear_commands();
  EXPECT_EQ(drain(queue), "3:0 2:0 ");
}

TEST(TxQueue, CloseWakesPopAndKeepsWhatWaits)
{
  TxQueue queue(4, 5);
  std::thread closer([&queue] {
      std::this_thread::sleep_for(milliseconds(20));
      queue.close();
    });
  Frame f;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(queue.pop(f, std::chrono::seconds(5)));
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
  closer.join();
  queue.push(frame(1), Kind::kEvent);
  EXPECT_TRUE(queue.pop(f, milliseconds(0)));
}

TEST(TxQueue, StopDropsWaitingEventsAndCommandsOfItsBoardOnly)
{
  TxQueue queue(8, 5);  // 32..63 is board 1, 64..95 board 2
  queue.push(frame(33, 1), Kind::kEvent);
  queue.push(frame(65, 1), Kind::kEvent);
  queue.push(frame(34, 1), Kind::kCommand);
  queue.push(frame(66, 1), Kind::kCommand);
  queue.push(frame(35, 0), Kind::kStop);
  queue.push(frame(36, 0), Kind::kStop);  // stops do not drop each other
  queue.push(frame(37, 1), Kind::kEvent);  // after the stop: goes out
  EXPECT_EQ(drain(queue), "35:0 36:0 65:1 37:1 66:1 ");
}

TEST(TxQueue, DropSafeTakesBackOnlySafeFrames)
{
  TxQueue queue(4, 5);
  queue.push_safe(frame(1, 0));
  queue.push_safe(frame(2, 0));
  queue.push(frame(2, 5), Kind::kCommand);
  queue.drop_safe(1);
  queue.drop_safe(2);
  queue.drop_safe(3);
  EXPECT_EQ(drain(queue), "2:5 ");
}

TEST(TxQueue, RequeuedStopIsFirstAndDropsNothing)
{
  TxQueue queue(4, 5);
  queue.push(frame(2, 0), Kind::kStop);
  queue.push(frame(3, 1), Kind::kCommand);
  queue.requeue_stop(frame(1, 0));
  queue.requeue_stop(frame(1, 0));
  EXPECT_EQ(drain(queue), "1:0 2:0 3:1 ");
}

TEST(TxQueue, ClearEventsKeepsStopsAndCommands)
{
  TxQueue queue(4, 0);
  queue.push(frame(1), Kind::kCommand);
  queue.push(frame(2), Kind::kEvent);
  queue.push(frame(3), Kind::kStop);
  EXPECT_EQ(queue.clear_events(), 1u);
  Frame f;
  Kind kind;
  ASSERT_TRUE(queue.pop(f, milliseconds(0), &kind));
  EXPECT_EQ(kind, Kind::kStop);
  ASSERT_TRUE(queue.pop(f, milliseconds(0), &kind));
  EXPECT_EQ(kind, Kind::kCommand);
  EXPECT_FALSE(queue.pop(f, milliseconds(0)));
}

TEST(TxQueue, FiftyCommandsOfOneIdLeaveOneFrameTheNewest)
{
  TxQueue queue(4, 5);
  for (uint8_t value = 1; value <= 50; ++value) {
    queue.push(frame(33, value), Kind::kCommand);
  }
  EXPECT_EQ(queue.replaced(), 49u);
  EXPECT_EQ(drain(queue), "33:50 ");
  EXPECT_EQ(drain(queue), "");
}

TEST(TxQueue, EachTypeOfABoardHasItsOwnSlot)
{
  TxQueue queue(4, 5);
  queue.push(frame(33, 1), Kind::kCommand);  // board 1, first type
  queue.push(frame(34, 1), Kind::kCommand);  // board 1, second type: a slot of its own
  queue.push(frame(33, 2), Kind::kCommand);
  EXPECT_EQ(drain(queue), "33:2 34:1 ");
  EXPECT_EQ(queue.replaced(), 1u);
}

TEST(TxQueue, ReplacedCountsOnlyCommandsTakenByNewerOnes)
{
  TxQueue queue(8, 0);
  queue.push(frame(1, 1), Kind::kEvent);
  queue.push(frame(1, 2), Kind::kEvent);  // events are all kept
  queue.push(frame(2, 1), Kind::kStop);
  queue.push(frame(2, 1), Kind::kStop);  // a repeated stop is one stop
  queue.push_safe(frame(3, 0));
  queue.push(frame(3, 5), Kind::kCommand);  // a command after a waiting safe frame of its id
  EXPECT_EQ(queue.replaced(), 0u);
  EXPECT_EQ(drain(queue), "2:1 1:1 1:2 3:5 ");
}

TEST(TxQueue, ACommandIsNotMergedWithAStopOrASafeFrameOfAnotherId)
{
  TxQueue queue(4, 0);
  queue.push_safe(frame(1, 0));
  queue.push(frame(2, 7), Kind::kCommand);
  queue.push(frame(3, 0), Kind::kStop);
  queue.push(frame(2, 8), Kind::kCommand);
  EXPECT_EQ(drain(queue), "3:0 1:0 2:8 ");
}

TEST(TxQueue, AfterAStopTheNextCommandWaitsBehindItAndIsNotCounted)
{
  TxQueue queue(4, 0);
  queue.push(frame(4, 1), Kind::kCommand);
  queue.push(frame(4, 0), Kind::kStop);  // drops the waiting command
  queue.push(frame(4, 2), Kind::kCommand);
  EXPECT_EQ(queue.replaced(), 0u);
  EXPECT_EQ(drain(queue), "4:0 4:2 ");
}

TEST(TxQueue, KeepCommandsSinceKeepsTheFreshOnesAndDropsSafeFrames)
{
  const auto steady_ns = [] {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    };
  TxQueue queue(4, 0);
  queue.push(frame(1, 1), Kind::kCommand);
  queue.push_safe(frame(2, 0));
  const auto kept = queue.keep_commands_since(steady_ns() - 1000000000);
  EXPECT_EQ(kept, std::vector<uint16_t>({1}));
  EXPECT_EQ(drain(queue), "1:1 ");

  queue.push(frame(3, 1), Kind::kCommand);
  // every command is older than a limit in the future
  EXPECT_TRUE(queue.keep_commands_since(steady_ns() + 1000000000).empty());
  EXPECT_EQ(drain(queue), "");
}
