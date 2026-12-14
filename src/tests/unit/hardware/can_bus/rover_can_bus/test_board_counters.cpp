// BoardCounters: what the driver counts for each board, from the refusals of the tx topic check to
// the safe frames of the watchdog.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "rover_can_bus/board_rules/bus_map.hpp"
#include "rover_can_bus/can_bus/driver/board_counters.hpp"
#include "rover_can_bus/can_bus/driver/driver.hpp"
#include "rover_can_bus/can_bus/queue/tx_queue.hpp"
#include "rover_can_bus/can_bus/topics/tx_check.hpp"

namespace
{

using rover_can_bus::Accepted;
using rover_can_bus::BoardCounters;
using rover_can_bus::BoardCounterTable;
using rover_can_bus::BoardStats;
using rover_can_bus::Bus;
using rover_can_bus::BusMap;
using rover_can_bus::ClassSpec;
using rover_can_bus::DeviceSpec;
using rover_can_bus::Driver;
using rover_can_bus::DriverOptions;
using rover_can_bus::Frame;
using rover_can_bus::Kind;
using rover_can_bus::MessageSpec;
using rover_can_bus::Refusal;
using rover_can_bus::RefusalReason;
using rover_can_bus::SafeRule;
using rover_can_bus::SendResult;
using rover_can_bus::TxCheck;
using rover_can_bus::TxQueue;

constexpr int kShift = 5;

std::vector<ClassSpec> classes()
{
  const MessageSpec drive{"drive_pwm", 8, "command", 2, {0, 0}, true};
  const MessageSpec velocity{"input_vel", 13, "command", 4, {1, 2, 3, 255}, false};
  return {{"wheel", {drive}}, {"odrive", {velocity}}};
}

std::vector<DeviceSpec> devices()
{
  return {{"fr", 1, "wheel", 1}, {"elbow", 7, "odrive", 1}};
}

Frame frame(uint16_t id, uint8_t value = 0)
{
  Frame f;
  f.id = id;
  f.length = 1;
  f.data[0] = value;
  return f;
}

// What the fake bus hears and has been sent.
struct Wire
{
  std::mutex mutex;
  std::vector<Frame> incoming;
  std::atomic<int> sent{0};
};

class QuietBus : public Bus
{
public:
  explicit QuietBus(Wire & wire)
  : wire_(wire) {}

  bool receive(std::vector<Frame> & out, std::size_t max, int timeout_ms) override
  {
    {
      std::lock_guard<std::mutex> lock(wire_.mutex);
      if (!wire_.incoming.empty()) {
        const std::size_t count = std::min(max, wire_.incoming.size());
        out.insert(out.end(), wire_.incoming.begin(), wire_.incoming.begin() + count);
        wire_.incoming.erase(wire_.incoming.begin(), wire_.incoming.begin() + count);
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 2)));
    return true;
  }

  SendResult send(const Frame &) override
  {
    ++wire_.sent;
    return SendResult::kSent;
  }

  uint64_t dropped() const override {return 0;}
  uint64_t error_frames() const override {return 0;}
  bool bus_off() const override {return false;}

private:
  Wire & wire_;
};

template<class F>
bool eventually(F condition)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!condition()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return true;
}

class BoardCountersTest : public ::testing::Test
{
protected:
  BoardCountersTest()
  {
    options.command_timeout_ns = 30000000;
    options.reconnect_ns = 20000000;
    options.id_shift = 0;  // each id its own board
    options.event_queue = 8;
    options.rx_batch = 16;
    options.retry_pause_ns = 200000;
    options.retry_for_ns = 20000000;
    options.report_every_ns = 1000000000;
    options.safe_retry_every_ns = 100000000;
    options.receive_wait_ns = 5000000;
    options.link_wait_ns = 5000000;
    options.send_tick_min_ns = 1000000;
    options.send_tick_max_ns = 5000000;
  }

  std::unique_ptr<Driver> make(std::vector<SafeRule> rules = {}, bool bus_open = true)
  {
    return std::make_unique<Driver>(
      options, rules,
      [this, bus_open](std::string & why) -> std::unique_ptr<Bus> {
        if (!bus_open) {
          why = "closed";
          return nullptr;
        }
        return std::make_unique<QuietBus>(wire);
      },
      [](const Frame &) {}, [](const std::string &) {});
  }

  BoardStats of(Driver & driver, uint8_t node)
  {
    const auto stats = driver.stats();
    const auto found = stats.boards.find(node);
    return found == stats.boards.end() ? BoardStats() : found->second;
  }

  Wire wire;
  DriverOptions options;
};

}  // namespace

TEST(BoardCounters, EachRefusalOfTheTxCheckIsCountedUnderItsReason)
{
  const BusMap map(kShift, classes(), devices());
  const TxCheck check(map, kShift);
  const std::array<uint8_t, rover_can_bus::kMaxData> data{};
  BoardCounters counters;
  const auto refuse = [&](uint8_t node_id, uint8_t type, uint8_t length) {
      const auto result = check.check(1, node_id, type, length, data);
      ASSERT_TRUE(std::holds_alternative<Refusal>(result));
      counters.refuse(std::get<Refusal>(result).reason);
    };
  refuse(2, 8, 2);  // a frame for another board on the tx topic of fr
  refuse(1, 13, 2);  // a type the class lacks
  refuse(1, 8, 5);  // a wrong length
  refuse(1, 8, 6);
  EXPECT_TRUE(std::holds_alternative<Accepted>(check.check(1, 1, 8, 2, data)));

  const BoardStats stats = counters.snapshot();
  EXPECT_EQ(stats.refused_wrong_node, 1u);
  EXPECT_EQ(stats.refused_not_in_class, 1u);
  EXPECT_EQ(stats.refused_wrong_length, 2u);
  EXPECT_EQ(stats.refused(), 4u);
}

TEST(BoardCounters, StoppedAndFullQueueRefusalsAddToTheTotal)
{
  BoardCounters counters;
  ++counters.refused_stopped;
  ++counters.refused_queue_full;
  counters.refuse(RefusalReason::kWrongNode);
  EXPECT_EQ(counters.snapshot().refused(), 3u);
}

TEST(BoardCounters, TheTableKeepsOneSetPerBoard)
{
  BoardCounterTable table;
  ++table.of(1).sent;
  ++table.of(2).sent;
  ++table.of(2).sent;
  EXPECT_EQ(table.of(1).snapshot().sent, 1u);
  EXPECT_EQ(table.of(2).snapshot().sent, 2u);
  EXPECT_EQ(table.of(3).snapshot().sent, 0u);
}

TEST(BoardCounters, ANewerCommandIsCountedAsReplacedForItsBoard)
{
  BoardCounterTable table;
  TxQueue queue(8, kShift, &table);
  const uint16_t id = (1 << kShift) | 8;  // type 8 of board 1
  queue.push(frame(id, 1), Kind::kCommand);
  queue.push(frame(id, 2), Kind::kCommand);
  queue.push(frame((2 << kShift) | 8, 1), Kind::kCommand);
  EXPECT_EQ(table.of(1).snapshot().replaced, 1u);
  EXPECT_EQ(table.of(2).snapshot().replaced, 0u);
  EXPECT_EQ(queue.replaced(), 1u);
}

TEST_F(BoardCountersTest, ASilentCommandFiresASafeFrameThatIsCounted)
{
  SafeRule rule;
  rule.safe = frame(3, 0);
  rule.at_start = false;
  auto driver = make({rule});
  driver->start();
  ASSERT_TRUE(driver->send(frame(3, 5), Kind::kCommand));
  EXPECT_TRUE(eventually([&] {return of(*driver, 3).safe_frames >= 1;}));
  EXPECT_GE(of(*driver, 3).sent, 2u);  // the command, then its safe frame
  EXPECT_EQ(of(*driver, 4).safe_frames, 0u);
}

TEST_F(BoardCountersTest, HeartbeatsAndHeardFramesAreCountedPerBoard)
{
  auto driver = make();
  driver->start();
  ++driver->board_counters(3).heartbeats;
  ++driver->board_counters(3).heartbeats;
  {
    std::lock_guard<std::mutex> lock(wire.mutex);
    wire.incoming = {frame(3), frame(3), frame(4)};
  }
  EXPECT_TRUE(eventually([&] {return of(*driver, 3).rx_frames == 2;}));
  EXPECT_EQ(of(*driver, 3).heartbeats, 2u);
  EXPECT_EQ(of(*driver, 4).rx_frames, 1u);
}

TEST_F(BoardCountersTest, AStoppedBoardRefusesAndTheCountIsItsOwn)
{
  auto driver = make();
  driver->set_board(3, false);
  driver->start();
  EXPECT_FALSE(driver->send(frame(3, 1), Kind::kCommand));
  EXPECT_TRUE(driver->send(frame(4, 1), Kind::kCommand));
  EXPECT_EQ(of(*driver, 3).refused_stopped, 1u);
  EXPECT_EQ(of(*driver, 4).refused_stopped, 0u);
}

TEST_F(BoardCountersTest, AnEventWhileTheBusIsLostIsCountedAsRefusedForItsBoard)
{
  auto driver = make({}, false);
  driver->start();
  EXPECT_FALSE(driver->send(frame(5, 1), Kind::kEvent));
  EXPECT_EQ(of(*driver, 5).refused_queue_full, 1u);
  EXPECT_EQ(driver->stats().events_refused, 1u);
}
