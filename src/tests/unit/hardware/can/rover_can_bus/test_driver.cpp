#include <gtest/gtest.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <set>
#include <stdexcept>
#include <thread>

#include "rover_can_bus/can_bus/driver/driver.hpp"
#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"
#include "rover_can_bus/frame/interface_counters.hpp"
#include "rover_can_bus/frame/socket_can.hpp"

using namespace rover_can_bus;  // NOLINT
using std::chrono::milliseconds;

namespace
{

// What the fake buses talk to. It outlives them, so a reopened bus sees the same wire.
struct Wire
{
  std::mutex mutex;
  std::condition_variable changed;
  std::vector<Frame> sent;
  std::vector<Frame> incoming;
  std::set<uint16_t> busy_ids;
  int busy_times = 0;
  int busy_seen = 0;
  bool hold = false;  // send() blocks
  bool holding = false;
  bool down = false;  // lost and not openable
  std::vector<int> send_affinity;  // cpus of the thread that last called send()

  template<class F>
  auto with(F f)
  {
    std::lock_guard<std::mutex> lock(mutex);
    return f();
  }

  std::vector<Frame> sent_copy() {return with([this] {return sent;});}
};

class FakeBus : public Bus
{
public:
  explicit FakeBus(Wire & wire)
  : wire_(wire) {}

  bool receive(std::vector<Frame> & out, std::size_t max, int timeout_ms) override
  {
    std::unique_lock<std::mutex> lock(wire_.mutex);
    wire_.changed.wait_for(
      lock, milliseconds(timeout_ms), [this] {return wire_.down || !wire_.incoming.empty();});
    const auto count = std::min(max, wire_.incoming.size());
    out.insert(out.end(), wire_.incoming.begin(), wire_.incoming.begin() + count);
    wire_.incoming.erase(wire_.incoming.begin(), wire_.incoming.begin() + count);
    return !wire_.down;
  }

  SendResult send(const Frame & frame) override
  {
    std::unique_lock<std::mutex> lock(wire_.mutex);
    wire_.send_affinity = thread_affinity();
    if (wire_.hold) {
      wire_.holding = true;
      wire_.changed.wait(lock, [this] {return !wire_.hold;});
    }
    if (wire_.down) {
      return SendResult::kLost;
    }
    if (wire_.busy_ids.count(frame.id) != 0 || wire_.busy_times > 0) {
      --wire_.busy_times;
      ++wire_.busy_seen;
      return SendResult::kBusy;
    }
    wire_.sent.push_back(frame);
    return SendResult::kSent;
  }

  uint64_t dropped() const override {return 3;}
  uint64_t error_frames() const override {return 2;}
  bool bus_off() const override {return false;}

private:
  Wire & wire_;
};

Frame frame(uint16_t id, uint8_t value = 0)
{
  Frame f;
  f.id = id;
  f.length = 1;
  f.data[0] = value;
  return f;
}

SafeRule rule(uint16_t id, bool at_start = true)
{
  SafeRule r;
  r.safe = frame(id, 0);
  r.at_start = at_start;
  return r;
}

template<class F>
bool eventually(F condition)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!condition()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(milliseconds(1));
  }
  return true;
}

std::string text(const std::vector<Frame> & frames)
{
  std::string out;
  for (const auto & f : frames) {
    out += std::to_string(f.id) + ":" + std::to_string(f.data[0]) + " ";
  }
  return out;
}

class DriverTest : public ::testing::Test
{
protected:
  DriverTest()
  {
    options.command_timeout_ns = 10000000000;  // silent only where a test wants it
    options.reconnect_ns = 20000000;
    options.id_shift = 0;  // each id its own board, unless a test is about boards
    options.event_queue = 256;
    options.rx_batch = 64;
    options.rx_timing = true;
    options.retry_pause_ns = 200000;
    options.retry_for_ns = 20000000;
    options.report_every_ns = 1000000000;
    options.safe_retry_every_ns = 100000000;
    options.receive_wait_ns = 50000000;
    options.link_wait_ns = 10000000;
    options.send_tick_min_ns = 1000000;
    options.send_tick_max_ns = 10000000;
  }

  std::unique_ptr<Driver> make(
    std::vector<SafeRule> rules = {}, Driver::FrameCallback on_frame = [] (const Frame &) {})
  {
    return std::make_unique<Driver>(
      options, rules,
      [this](std::string & why) -> std::unique_ptr<Bus> {
        if (wire.with([this] {return wire.down;})) {
          why = "down";
          return nullptr;
        }
        return std::make_unique<FakeBus>(wire);
      },
      on_frame,
      [this](const std::string & message) {
        std::lock_guard<std::mutex> lock(log_mutex);
        log += message + "\n";
      });
  }

  bool logged(const std::string & part)
  {
    std::lock_guard<std::mutex> lock(log_mutex);
    return log.find(part) != std::string::npos;
  }

  bool sent_is(const std::string & expected)
  {
    return eventually([&] {return text(wire.sent_copy()) == expected;});
  }

  // Blocks the send thread inside send() with the event 99, so that frames pile up behind it.
  void hold(Driver & driver)
  {
    wire.with([this] {wire.hold = true;});
    driver.send(frame(99), Kind::kEvent);
    ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.holding;});}));
  }

  void release()
  {
    wire.with([this] {wire.hold = false;});
    wire.changed.notify_all();
  }

  // A frame of a board arrives from the bus.
  void hear(uint16_t id)
  {
    wire.with([&] {wire.incoming.push_back(frame(id));});
    wire.changed.notify_all();
  }

  void set_down(bool down)
  {
    wire.with([&] {wire.down = down;});
    wire.changed.notify_all();
  }

  Wire wire;
  DriverOptions options;
  std::mutex log_mutex;
  std::string log;
};

}  // namespace

TEST_F(DriverTest, StopThenEventThenNewestCommand)
{
  auto driver = make();
  driver->start();
  hold(*driver);
  driver->send(frame(1, 1), Kind::kCommand);
  driver->send(frame(2, 1), Kind::kEvent);
  driver->send(frame(1, 2), Kind::kCommand);
  driver->send(frame(3, 1), Kind::kStop);
  release();
  EXPECT_TRUE(sent_is("99:0 3:1 2:1 1:2 ")) << text(wire.sent_copy());
}

TEST_F(DriverTest, SafeFramesAtStartAndOnStop)
{
  auto driver = make({rule(10), rule(11, false)});
  driver->start();
  EXPECT_TRUE(sent_is("10:0 "));
  driver->send(frame(11, 5), Kind::kCommand);
  EXPECT_TRUE(sent_is("10:0 11:5 "));
  driver->stop();
  EXPECT_EQ(text(wire.sent_copy()), "10:0 11:5 10:0 11:0 ");
  EXPECT_FALSE(driver->send(frame(11, 5), Kind::kCommand));
  EXPECT_FALSE(driver->stats().connected);
}

TEST_F(DriverTest, StopSendsNeitherWaitingEventsNorWaitingCommands)
{
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(sent_is("10:0 "));
  hold(*driver);
  driver->send(frame(1, 1), Kind::kCommand);
  driver->send(frame(2, 1), Kind::kEvent);
  std::thread stopper([&driver] {driver->stop();});
  std::this_thread::sleep_for(milliseconds(20));
  release();
  stopper.join();
  EXPECT_EQ(text(wire.sent_copy()), "10:0 99:0 10:0 ");  // the event 2:1 is dropped on exit
}

TEST_F(DriverTest, SafeFrameWhenACommandGoesSilent)
{
  options.command_timeout_ns = 50000000;
  auto driver = make({rule(11, false)});
  driver->start();
  std::this_thread::sleep_for(milliseconds(80));
  EXPECT_EQ(text(wire.sent_copy()), "");
  const auto start = std::chrono::steady_clock::now();
  driver->send(frame(11, 5), Kind::kCommand);
  ASSERT_TRUE(eventually([this] {return wire.sent_copy().size() >= 3;}));
  EXPECT_GE(std::chrono::steady_clock::now() - start, milliseconds(100));  // two timeouts
  const auto sent = wire.sent_copy();
  EXPECT_EQ(text({sent.begin(), sent.begin() + 3}), "11:5 11:0 11:0 ");
}

TEST_F(DriverTest, ReopensALostBusSendsSafeFirstThenTheNewestFreshCommand)
{
  auto driver = make({rule(10), rule(11, false)});
  driver->start();
  driver->send(frame(11, 5), Kind::kCommand);
  ASSERT_TRUE(sent_is("10:0 11:5 "));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return !driver->stats().connected && logged("cannot open");}));
  EXPECT_TRUE(driver->send(frame(1, 7), Kind::kCommand));
  wire.with([this] {wire.sent.clear();});
  set_down(false);
  EXPECT_TRUE(sent_is("10:0 11:0 1:7 ")) << text(wire.sent_copy());
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(text(wire.sent_copy()), "10:0 11:0 1:7 ");
  const auto stats = driver->stats();
  EXPECT_TRUE(stats.connected);
  EXPECT_EQ(stats.reconnects, 1u);
  EXPECT_EQ(stats.kernel_dropped, 6u);  // both buses
  EXPECT_EQ(stats.error_frames, 4u);
  EXPECT_TRUE(logged("bus lost"));
}

TEST_F(DriverTest, FiftyCommandsWhileTheBusIsDownGiveOneFrameTheNewest)
{
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(sent_is("10:0 "));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return !driver->stats().connected && logged("cannot open");}));
  for (uint8_t value = 1; value <= 50; ++value) {
    EXPECT_TRUE(driver->send(frame(1, value), Kind::kCommand));
  }
  wire.with([this] {wire.sent.clear();});
  set_down(false);
  EXPECT_TRUE(sent_is("10:0 1:50 ")) << text(wire.sent_copy());  // the safe frame, then the newest
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(text(wire.sent_copy()), "10:0 1:50 ");
  EXPECT_EQ(driver->stats().replaced, 49u);
}

TEST_F(DriverTest, ACommandOlderThanTheTimeoutIsForgottenWhenTheBusReturns)
{
  options.command_timeout_ns = 50000000;
  auto driver = make();
  driver->start();
  set_down(true);
  ASSERT_TRUE(eventually([&] {return !driver->stats().connected && logged("cannot open");}));
  EXPECT_TRUE(driver->send(frame(1, 7), Kind::kCommand));
  std::this_thread::sleep_for(milliseconds(120));  // more than the timeout
  set_down(false);
  ASSERT_TRUE(eventually([&] {return driver->stats().connected;}));
  std::this_thread::sleep_for(milliseconds(100));
  EXPECT_EQ(text(wire.sent_copy()), "");
}

TEST_F(DriverTest, ACommandReplacesTheWaitingOneOfItsIdAndIsCounted)
{
  auto driver = make();
  driver->start();
  hold(*driver);
  for (uint8_t value = 1; value <= 50; ++value) {
    driver->send(frame(1, value), Kind::kCommand);
  }
  driver->send(frame(2, 9), Kind::kCommand);  // another type of frame is another slot
  release();
  EXPECT_TRUE(sent_is("99:0 1:50 2:9 ")) << text(wire.sent_copy());
  EXPECT_EQ(driver->stats().replaced, 49u);
}

TEST_F(DriverTest, AStopStaysAndIsNotReplacedOrMergedWithCommands)
{
  auto driver = make();
  driver->start();
  hold(*driver);
  driver->send(frame(3, 5), Kind::kCommand);  // before the stop: dropped by it
  driver->send(frame(3, 1), Kind::kStop);
  driver->send(frame(3, 6), Kind::kCommand);  // after the stop: goes out behind it
  driver->send(frame(3, 7), Kind::kCommand);  // replaces 3:6 only
  release();
  EXPECT_TRUE(sent_is("99:0 3:1 3:7 ")) << text(wire.sent_copy());
  // only 3:6 was replaced, the stop and the dropped 3:5 are left out
  EXPECT_EQ(driver->stats().replaced, 1u);
}

TEST_F(DriverTest, ASafeFrameIsNotReplacedByCommandsOfAnotherType)
{
  wire.with([this] {wire.hold = true;});  // the send thread blocks on the safe frame of the start
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.holding;});}));
  driver->send(frame(11, 5), Kind::kCommand);
  driver->send(frame(11, 6), Kind::kCommand);
  release();
  EXPECT_TRUE(sent_is("10:0 11:6 ")) << text(wire.sent_copy());
  EXPECT_EQ(driver->stats().replaced, 1u);  // only 11:5, taken by 11:6
}

TEST_F(DriverTest, ABoardHeardAgainAfterASilenceLosesWhatWaitedForIt)
{
  options.id_shift = 5;  // node 1 owns 32..63, node 2 owns 64..95
  options.board_silent_ns = 30000000;
  auto driver = make();
  driver->start();
  hear(32);
  std::this_thread::sleep_for(milliseconds(80));  // board 1 is silent for longer than 30 ms
  hold(*driver);
  driver->send(frame(33, 1), Kind::kCommand);
  driver->send(frame(33, 2), Kind::kCommand);
  driver->send(frame(65, 9), Kind::kCommand);  // board 2 kept talking
  hear(32);  // board 1 is back: it has restarted
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.incoming.empty();});}));
  std::this_thread::sleep_for(milliseconds(30));
  release();
  EXPECT_TRUE(sent_is("99:0 65:9 ")) << text(wire.sent_copy());
  driver->send(frame(33, 3), Kind::kCommand);  // only commands given after the return are sent
  EXPECT_TRUE(sent_is("99:0 65:9 33:3 ")) << text(wire.sent_copy());
}

TEST_F(DriverTest, ABoardSpeakingAgainRightAfterALostBusKeepsTheNewestCommand)
{
  options.id_shift = 5;
  options.board_silent_ns = 30000000;
  auto driver = make();
  driver->start();
  hear(32);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.incoming.empty();});}));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return !driver->stats().connected && logged("cannot open");}));
  driver->send(frame(33, 7), Kind::kCommand);
  std::this_thread::sleep_for(milliseconds(80));  // longer than board_silent_ns
  hear(32);  // waits on the wire until the bus is back
  set_down(false);
  // the silence was the bus, not the board
  EXPECT_TRUE(sent_is("33:7 ")) << text(wire.sent_copy());
}

TEST_F(DriverTest, AStoppedBoardStartedAgainIsNotTakenForARestartedOne)
{
  options.id_shift = 5;
  options.board_silent_ns = 30000000;
  auto driver = make();
  driver->start();
  hear(32);
  std::this_thread::sleep_for(milliseconds(10));
  driver->set_board(1, false);
  std::this_thread::sleep_for(milliseconds(80));
  driver->set_board(1, true);
  hold(*driver);
  driver->send(frame(33, 4), Kind::kCommand);
  hear(32);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.incoming.empty();});}));
  std::this_thread::sleep_for(milliseconds(30));
  release();
  EXPECT_TRUE(sent_is("99:0 33:4 ")) << text(wire.sent_copy());
}

TEST_F(DriverTest, StartsWithoutABus)
{
  set_down(true);
  auto driver = make({rule(10)});
  driver->start();
  EXPECT_FALSE(driver->stats().connected);
  set_down(false);
  EXPECT_TRUE(sent_is("10:0 "));
}

TEST_F(DriverTest, BusySendIsRetried)
{
  auto driver = make();
  driver->start();
  wire.with([this] {wire.busy_times = 5;});
  driver->send(frame(2, 1), Kind::kEvent);
  EXPECT_TRUE(sent_is("2:1 "));
  EXPECT_EQ(driver->stats().send_failed, 0u);
}

TEST_F(DriverTest, EndlessBusyIsGivenUpAndReported)
{
  auto driver = make();
  driver->start();
  wire.with([this] {wire.busy_ids = {2};});
  driver->send(frame(2, 1), Kind::kEvent);
  EXPECT_TRUE(eventually([&] {return driver->stats().send_failed == 1;}));
  EXPECT_TRUE(eventually([this] {return logged("could not be sent");}));
  driver->send(frame(3, 1), Kind::kEvent);
  EXPECT_TRUE(sent_is("3:1 "));
}

TEST_F(DriverTest, StopPassesAFrameBeingRetried)
{
  auto driver = make();
  driver->start();
  wire.with([this] {wire.busy_ids = {2};});
  driver->send(frame(2, 1), Kind::kEvent);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.busy_seen > 0;});}));
  driver->send(frame(3, 1), Kind::kStop);
  EXPECT_TRUE(sent_is("3:1 "));
  EXPECT_EQ(driver->stats().send_failed, 0u);  // sent while the other was still waiting
}

TEST_F(DriverTest, StopGivenUpOnABusyBusIsSentWhenItFrees)
{
  auto driver = make();
  driver->start();
  wire.with([this] {wire.busy_ids = {3};});
  driver->send(frame(3, 1), Kind::kStop);
  ASSERT_TRUE(eventually([&] {return driver->stats().send_failed >= 1;}));
  wire.with([this] {wire.busy_ids.clear();});
  EXPECT_TRUE(sent_is("3:1 "));
}

TEST_F(DriverTest, ExceptionInCallbackIsCountedAndReceivingGoesOn)
{
  std::atomic<int> good{0};
  auto driver = make(
    {}, [&good](const Frame & f) {
      if (f.id == 1) {
        throw std::runtime_error("bad");
      }
      ++good;
    });
  driver->start();
  wire.with([this] {wire.incoming = {frame(1), frame(2)};});
  wire.changed.notify_all();
  EXPECT_TRUE(eventually([&good] {return good == 1;}));
  wire.with([this] {wire.incoming = {frame(3)};});
  wire.changed.notify_all();
  EXPECT_TRUE(eventually([&good] {return good == 2;}));
  EXPECT_EQ(driver->stats().received, 3u);
  EXPECT_EQ(driver->stats().callback_errors, 1u);
  EXPECT_TRUE(eventually([this] {return logged("exception");}));
}

TEST_F(DriverTest, FullEventQueueIsReported)
{
  options.event_queue = 2;
  auto driver = make();
  driver->start();
  hold(*driver);
  EXPECT_TRUE(driver->send(frame(1), Kind::kEvent));
  EXPECT_TRUE(driver->send(frame(1), Kind::kEvent));
  EXPECT_FALSE(driver->send(frame(1), Kind::kEvent));
  EXPECT_EQ(driver->stats().events_refused, 1u);
  release();
  EXPECT_TRUE(eventually([this] {return logged("queue full");}));
}

TEST_F(DriverTest, NoPermissionForPriorityOnlyWarns)
{
  options.rx_priority = 10;
  options.tx_priority = 10;
  auto driver = make({rule(10)});
  driver->start();
  EXPECT_TRUE(sent_is("10:0 "));
}

TEST_F(DriverTest, CanBeStartedAgain)
{
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(sent_is("10:0 "));
  driver->stop();
  driver->start();
  ASSERT_TRUE(sent_is("10:0 10:0 10:0 "));
  driver->stop();
  EXPECT_EQ(text(wire.sent_copy()), "10:0 10:0 10:0 10:0 ");
}

TEST_F(DriverTest, StopDropsWhatWaitsForItsBoard)
{
  options.id_shift = 5;
  auto driver = make();
  driver->start();
  hold(*driver);  // 99 is on board 3
  driver->send(frame(33, 1), Kind::kEvent);  // e.g. an enable
  driver->send(frame(34, 1), Kind::kCommand);
  driver->send(frame(65, 1), Kind::kEvent);
  driver->send(frame(35, 0), Kind::kStop);
  release();
  ASSERT_TRUE(eventually([this] {return wire.sent_copy().size() >= 3;}));
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(text(wire.sent_copy()), "99:0 35:0 65:1 ");
}

TEST_F(DriverTest, StopDropsAFrameOfItsBoardBeingRetried)
{
  options.id_shift = 5;
  auto driver = make();
  driver->start();
  wire.with([this] {wire.busy_ids = {33};});
  driver->send(frame(33, 1), Kind::kEvent);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.busy_seen > 0;});}));
  driver->send(frame(35, 0), Kind::kStop);
  ASSERT_TRUE(sent_is("35:0 "));
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(driver->stats().send_failed, 0u);  // dropped, not retried until given up
}

TEST_F(DriverTest, EventsAreNotReplayedAfterAnOutage)
{
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(sent_is("10:0 "));
  hold(*driver);
  EXPECT_TRUE(driver->send(frame(2, 1), Kind::kEvent));  // waiting when the bus goes
  set_down(true);
  release();
  ASSERT_TRUE(eventually([&] {return logged("cannot open");}));
  EXPECT_FALSE(driver->send(frame(3, 1), Kind::kEvent));
  EXPECT_EQ(driver->stats().events_refused, 1u);
  EXPECT_TRUE(eventually([this] {return logged("frames refused");}));
  EXPECT_TRUE(driver->send(frame(4, 0), Kind::kStop));
  wire.with([this] {wire.sent.clear();});
  set_down(false);
  ASSERT_TRUE(eventually([this] {return wire.sent_copy().size() >= 2;}));
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(text(wire.sent_copy()), "4:0 10:0 ");  // a stop passes everything
}

TEST_F(DriverTest, StopCaughtByALostBusIsSentOnTheNextOne)
{
  auto driver = make();
  driver->start();
  wire.with([this] {wire.hold = true;});
  driver->send(frame(4, 1), Kind::kStop);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.holding;});}));
  set_down(true);
  release();
  ASSERT_TRUE(eventually([&] {return logged("cannot open");}));
  set_down(false);
  EXPECT_TRUE(sent_is("4:1 ")) << text(wire.sent_copy());
}

TEST_F(DriverTest, SafeFrameGivenUpAfterReconnectIsRetried)
{
  auto driver = make({rule(11, false)});
  driver->start();
  driver->send(frame(11, 5), Kind::kCommand);
  ASSERT_TRUE(sent_is("11:5 "));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return logged("cannot open");}));
  wire.with(
    [this] {
      wire.sent.clear();
      wire.busy_ids = {11};
    });
  set_down(false);
  ASSERT_TRUE(eventually([&] {return driver->stats().send_failed >= 2;}));
  driver->send(frame(2, 1), Kind::kEvent);  // other frames still get through
  ASSERT_TRUE(sent_is("2:1 "));
  wire.with([this] {wire.busy_ids.clear();});
  EXPECT_TRUE(sent_is("2:1 11:0 ")) << text(wire.sent_copy());
  std::this_thread::sleep_for(milliseconds(250));
  EXPECT_EQ(text(wire.sent_copy()), "2:1 11:0 ");  // once
}

TEST_F(DriverTest, NewerCommandReplacesAPendingSafeFrame)
{
  wire.busy_ids = {11};
  auto driver = make({rule(11)});
  driver->start();
  ASSERT_TRUE(eventually([&] {return driver->stats().send_failed >= 1;}));
  driver->send(frame(11, 5), Kind::kCommand);
  wire.with([this] {wire.busy_ids.clear();});
  std::this_thread::sleep_for(milliseconds(250));
  const auto sent = wire.sent_copy();
  ASSERT_FALSE(sent.empty());
  EXPECT_EQ(sent.back().data[0], 5) << text(sent);
}

TEST_F(DriverTest, CancelledIdsGetNoSafeFramesUntilCommandedAgain)
{
  options.command_timeout_ns = 50000000;
  options.cancels = {{20, {10, 11}}};
  auto driver = make({rule(10), rule(11, false)});
  driver->start();
  driver->send(frame(11, 5), Kind::kCommand);
  driver->send(frame(20, 1), Kind::kEvent);
  std::this_thread::sleep_for(milliseconds(20));
  wire.with([this] {wire.sent.clear();});
  std::this_thread::sleep_for(milliseconds(150));
  EXPECT_EQ(text(wire.sent_copy()), "");
  driver->send(frame(11, 6), Kind::kCommand);
  EXPECT_TRUE(eventually([this] {return text(wire.sent_copy()).find("11:6 11:0 ") == 0;}))
    << text(wire.sent_copy());
  // a cancelled at_start id stays quiet on a new bus too, an id in use gets its safe frame
  set_down(true);
  ASSERT_TRUE(eventually([&] {return logged("cannot open");}));
  wire.with([this] {wire.sent.clear();});
  set_down(false);
  EXPECT_TRUE(eventually([this] {return text(wire.sent_copy()).find("11:0 ") == 0;}))
    << text(wire.sent_copy());
  EXPECT_EQ(text(wire.sent_copy()).find("10:0"), std::string::npos);
}

TEST_F(DriverTest, CancelDropsAPendingSafeFrame)
{
  options.cancels = {{20, {10}}};
  wire.busy_ids = {10};
  auto driver = make({rule(10)});
  driver->start();
  ASSERT_TRUE(eventually([&] {return driver->stats().send_failed >= 1;}));
  driver->send(frame(20, 1), Kind::kEvent);
  ASSERT_TRUE(sent_is("20:1 "));
  wire.with([this] {wire.busy_ids.clear();});
  std::this_thread::sleep_for(milliseconds(250));
  EXPECT_EQ(text(wire.sent_copy()), "20:1 ");
}

// --- the gate of single boards: node = id >> 5, so 33.. are board 1 and 65.. board 2

class GateTest : public DriverTest
{
protected:
  GateTest() {options.id_shift = 5;}

  // How often the id was sent.
  int count(uint16_t id)
  {
    const auto sent = wire.sent_copy();
    return static_cast<int>(std::count_if(
             sent.begin(), sent.end(), [id](const Frame & f) {return f.id == id;}));
  }

  void clear() {wire.with([this] {wire.sent.clear();});}

  void receive(std::vector<Frame> frames)
  {
    wire.with([&] {wire.incoming = frames;});
    wire.changed.notify_all();
  }
};

TEST_F(GateTest, StoppingSendsTheSafeFramesOnceAndThenNothingToThatBoard)
{
  options.command_timeout_ns = 30000000;
  // 33 at start, 34 used, 35 never used, 65 another board
  auto driver = make({rule(33), rule(34, false), rule(35, false), rule(65)});
  driver->start();
  ASSERT_TRUE(driver->send(frame(34, 7), Kind::kCommand));
  ASSERT_TRUE(eventually([this] {return count(34) >= 1 && count(33) >= 1;}));
  EXPECT_TRUE(driver->board_enabled(1));
  driver->set_board(1, false);
  driver->set_board(1, false);  // twice changes nothing
  EXPECT_FALSE(driver->board_enabled(1));
  std::this_thread::sleep_for(milliseconds(20));
  clear();
  std::this_thread::sleep_for(milliseconds(200));
  EXPECT_EQ(count(33) + count(34) + count(35), 0) << text(wire.sent_copy());
  EXPECT_GE(count(65), 4);  // the other board keeps getting its safe frame

  EXPECT_FALSE(driver->send(frame(34, 9), Kind::kCommand));
  EXPECT_FALSE(driver->send(frame(36, 9), Kind::kEvent));
  EXPECT_FALSE(driver->send(frame(37, 9), Kind::kStop));
  EXPECT_TRUE(driver->send(frame(66, 9), Kind::kEvent));
  EXPECT_TRUE(eventually([this] {return count(66) == 1;}));
  EXPECT_EQ(driver->stats().refused_stopped, 3u);
  EXPECT_EQ(driver->stats().events_refused, 0u);
  EXPECT_EQ(driver->stats().send_failed, 0u);
  clear();
  driver->stop();  // no safe frames for the stopped board on the way out
  EXPECT_EQ(count(33) + count(34) + count(35) + count(36) + count(37), 0);
  EXPECT_GE(count(65), 1);
}

TEST_F(GateTest, WhatWaitsForAStoppedBoardIsDroppedAndItsStopsGoFirst)
{
  auto driver = make({rule(33), rule(34, false), rule(35, false), rule(65)});
  driver->start();
  ASSERT_TRUE(sent_is("33:0 65:0 "));
  driver->send(frame(34, 5), Kind::kCommand);
  ASSERT_TRUE(sent_is("33:0 65:0 34:5 "));
  clear();
  hold(*driver);
  driver->send(frame(34, 6), Kind::kCommand);
  driver->send(frame(66, 1), Kind::kCommand);
  driver->send(frame(36, 1), Kind::kStop);
  driver->send(frame(37, 1), Kind::kEvent);
  driver->set_board(1, false);
  release();
  // the accepted stop and the safe frames of the board (not 35, never used) in any order, as all
  // are stops, then the others; the waiting command and event of the board are gone
  ASSERT_TRUE(eventually([this] {return wire.sent_copy().size() >= 5;}));
  std::this_thread::sleep_for(milliseconds(150));
  auto sent = wire.sent_copy();
  ASSERT_EQ(sent.size(), 5u) << text(sent);
  std::sort(sent.begin() + 1, sent.end(), [](const Frame & a, const Frame & b) {
      return a.id < b.id;
    });
  EXPECT_EQ(text(sent), "99:0 33:0 34:0 36:1 66:1 ");
  EXPECT_EQ(wire.sent_copy().back().id, 66);
}

TEST_F(GateTest, AFrameBeingRetriedIsDroppedWhenItsBoardStops)
{
  auto driver = make();  // no safe frames: only the gate can drop it
  driver->start();
  wire.with([this] {wire.busy_ids = {33};});
  driver->send(frame(33, 1), Kind::kEvent);
  ASSERT_TRUE(eventually([this] {return wire.with([this] {return wire.busy_seen > 0;});}));
  driver->set_board(1, false);
  driver->set_board(1, true);  // even started again at once it is not sent
  wire.with([this] {wire.busy_ids.clear();});
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(text(wire.sent_copy()), "");
}

TEST_F(GateTest, SafeFramesOfAStopWaitOutABusyBusAndAreSentOnce)
{
  auto driver = make({rule(34, false)});
  driver->start();
  driver->send(frame(34, 5), Kind::kCommand);
  ASSERT_TRUE(sent_is("34:5 "));
  wire.with([this] {wire.busy_ids = {34};});
  driver->set_board(1, false);
  ASSERT_TRUE(eventually([&] {return driver->stats().send_failed >= 2;}));
  wire.with([this] {wire.busy_ids.clear();});
  EXPECT_TRUE(sent_is("34:5 34:0 ")) << text(wire.sent_copy());
  std::this_thread::sleep_for(milliseconds(250));
  EXPECT_EQ(text(wire.sent_copy()), "34:5 34:0 ");
}

TEST_F(GateTest, StoppedWhileTheBusIsGoneGetsItsSafeFramesOnceOnTheNextOne)
{
  auto driver = make({rule(33), rule(34, false), rule(65)});
  driver->start();
  driver->send(frame(34, 5), Kind::kCommand);
  ASSERT_TRUE(eventually([this] {return count(34) == 1;}));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return logged("cannot open");}));
  driver->set_board(1, false);
  clear();
  set_down(false);
  ASSERT_TRUE(eventually([this] {return count(33) == 1 && count(34) == 1 && count(65) == 1;}));
  set_down(true);
  ASSERT_TRUE(eventually([&] {return !driver->stats().connected;}));
  clear();
  set_down(false);
  ASSERT_TRUE(eventually([this] {return count(65) == 1;}));
  std::this_thread::sleep_for(milliseconds(150));
  EXPECT_EQ(count(33) + count(34), 0) << text(wire.sent_copy());
}

TEST_F(GateTest, StartingReplaysNothingAndSendsTheAtStartSafeFramesFirst)
{
  options.command_timeout_ns = 50000000;
  auto driver = make({rule(33), rule(34, false)});
  driver->start();
  driver->send(frame(34, 5), Kind::kCommand);
  ASSERT_TRUE(eventually([this] {return count(34) >= 1;}));
  driver->set_board(1, false);
  driver->send(frame(34, 6), Kind::kCommand);  // refused, not kept
  std::this_thread::sleep_for(milliseconds(30));
  clear();
  driver->set_board(1, true);
  driver->set_board(1, true);
  ASSERT_TRUE(eventually([this] {return count(33) >= 2;}));
  EXPECT_EQ(count(34), 0) << text(wire.sent_copy());  // not used since the start
  EXPECT_TRUE(driver->send(frame(34, 7), Kind::kCommand));
  EXPECT_TRUE(eventually([this] {
      return text(wire.sent_copy()).find("34:7 ") != std::string::npos;
    }));
  EXPECT_TRUE(eventually([this] {return count(34) >= 2;}));  // watched again
}

TEST_F(GateTest, AStopAndAStartAtOnceStillSendTheSafeFrames)
{
  auto driver = make({rule(34, false)});
  driver->start();
  driver->send(frame(34, 5), Kind::kCommand);
  ASSERT_TRUE(sent_is("34:5 "));
  hold(*driver);
  driver->set_board(1, false);
  driver->set_board(1, true);
  driver->send(frame(34, 8), Kind::kCommand);
  release();
  EXPECT_TRUE(sent_is("34:5 99:0 34:0 34:8 ")) << text(wire.sent_copy());
}

TEST_F(GateTest, FramesOfAStoppedBoardAreNotHandedOn)
{
  std::mutex m;
  std::vector<Frame> got;
  auto driver = make({}, [&](const Frame & f) {
        std::lock_guard<std::mutex> lock(m);
        got.push_back(f);
    });
  const auto seen = [&] {std::lock_guard<std::mutex> lock(m); return text(got);};
  driver->start();
  driver->set_board(1, false);
  receive({frame(33, 1), frame(65, 2), frame(34, 3)});
  EXPECT_TRUE(eventually([&] {return driver->stats().received == 3;}));
  EXPECT_TRUE(eventually([&] {return seen() == "65:2 ";})) << seen();
  EXPECT_EQ(driver->stats().ignored_stopped, 2u);
  driver->set_board(1, true);
  receive({frame(33, 4)});
  EXPECT_TRUE(eventually([&] {return seen() == "65:2 33:4 ";})) << seen();
}

TEST_F(GateTest, ABoardStoppedBeforeTheStartHearsNothingAtAll)
{
  auto driver = make({rule(33), rule(65)});
  driver->set_board(1, false);
  driver->start();
  ASSERT_TRUE(sent_is("65:0 "));
  driver->stop();
  driver->start();  // the choice holds
  ASSERT_TRUE(sent_is("65:0 65:0 65:0 "));
  driver->stop();
  EXPECT_EQ(count(33), 0);
  driver->set_board(1, true);
  driver->start();
  EXPECT_TRUE(eventually([this] {return count(33) == 1;}));
}

// for the thread and address sanitizers
TEST_F(DriverTest, SendingFromSeveralThreadsThroughOutages)
{
  options.id_shift = 5;
  options.command_timeout_ns = 2000000;
  options.reconnect_ns = 1000000;
  options.cancels = {{40, {33, 34}}, {41, {35}}};
  auto driver = make({rule(33), rule(34, false), rule(35)});
  driver->start();
  std::atomic<bool> done{false};
  const auto sender = [&](Kind kind) {
      for (uint16_t i = 0; !done; ++i) {
        driver->send(frame(33 + i % 9, 1), kind);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
      }
    };
  std::thread commands(sender, Kind::kCommand);
  std::thread events(sender, Kind::kEvent);
  std::thread stops(sender, Kind::kStop);
  std::thread gates([&] {
      for (int i = 0; !done; ++i) {
        driver->set_board(1, i % 2 != 0);
        driver->board_enabled(1);
        driver->stats();
        std::this_thread::sleep_for(milliseconds(3));
      }
    });
  for (int i = 0; i < 20; ++i) {
    const auto busy = i % 3 == 0 ? std::set<uint16_t>{33, 35} : std::set<uint16_t>{};
    wire.with([&] {wire.busy_ids = busy;});
    set_down(i % 4 == 3);
    std::this_thread::sleep_for(milliseconds(15));
  }
  done = true;
  commands.join();
  events.join();
  stops.join();
  gates.join();
  driver->stop();
  EXPECT_GT(driver->stats().sent, 0u);
}

// A machine without vcan0 skips a socket test. With BUS_TESTS_REQUIRED=1 that is a failure.
#define SKIP_WITHOUT_BUS(why) \
  do { \
    const char * required = std::getenv("BUS_TESTS_REQUIRED"); \
    if (required != nullptr && std::string(required) == "1") { \
      FAIL() << "BUS_TESTS_REQUIRED=1: " << (why); \
    } \
    GTEST_SKIP() << (why); \
  } while (false)

// Ids high in the range, so that other users of vcan0 do not get in the way.
TEST(SocketCan, FiltersStampsAndCarriesFrames)
{
  std::string why;
  SocketOptions options;
  options.channel = "vcan0";
  auto all = open_socket_can(options, why);
  if (!all) {
    SKIP_WITHOUT_BUS(why);
  }
  options.node_ids = {61};
  auto filtered = open_socket_can(options, why);
  ASSERT_TRUE(filtered) << why;

  const uint16_t wanted = make_id(61, 3, 5);
  const uint16_t other = make_id(62, 3, 5);
  ASSERT_EQ(all->send(frame(other, 1)), SendResult::kSent);
  ASSERT_EQ(all->send(frame(wanted, 2)), SendResult::kSent);
  std::vector<Frame> got;
  ASSERT_TRUE(filtered->receive(got, 16, 1000));
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].id, wanted);
  EXPECT_EQ(got[0].length, 1);
  EXPECT_EQ(got[0].data[0], 2);
  EXPECT_GT(got[0].stamp_ns, 0);
  EXPECT_EQ(filtered->dropped(), 0u);
  EXPECT_FALSE(filtered->bus_off());

  // a burst is read in order, no more than max at once
  for (uint8_t i = 0; i < 10; ++i) {
    ASSERT_EQ(all->send(frame(wanted, i)), SendResult::kSent);
  }
  got.clear();
  ASSERT_TRUE(filtered->receive(got, 4, 1000));
  EXPECT_EQ(got.size(), 4u);
  ASSERT_TRUE(filtered->receive(got, 16, 1000));
  ASSERT_EQ(got.size(), 10u);
  EXPECT_EQ(got.back().data[0], 9);
}

TEST(SocketCan, FrameWithoutKernelStampGetsTheClockNotZero)
{
  EXPECT_EQ(stamp_or_now(123456789), 123456789);
  const auto before = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  const int64_t stamp = stamp_or_now(0);
  EXPECT_GE(stamp, before);
  EXPECT_LT(stamp - before, 1000000000);
}

TEST(SocketCan, CountsFramesDroppedByTheKernel)
{
  std::string why;
  SocketOptions options;
  options.channel = "vcan0";
  auto sender = open_socket_can(options, why);
  if (!sender) {
    SKIP_WITHOUT_BUS(why);
  }
  options.rx_buffer = 1;  // the kernel's smallest
  options.node_ids = {60};
  auto small = open_socket_can(options, why);
  ASSERT_TRUE(small) << why;
  for (int i = 0; i < 200; ++i) {
    sender->send(frame(make_id(60, 1, 5)));
  }
  std::vector<Frame> got;
  do {
    got.clear();
    ASSERT_TRUE(small->receive(got, 64, 20));
  } while (!got.empty());
  sender->send(frame(make_id(60, 1, 5)));  // carries the count
  ASSERT_TRUE(small->receive(got, 64, 1000));
  EXPECT_GT(small->dropped(), 0u);
}

// vcan passes on an error frame written by another socket, as a real controller would report one.
TEST(SocketCan, CountsErrorFramesAndSeesBusOff)
{
  std::string why;
  SocketOptions options;
  options.channel = "vcan0";
  options.node_ids = {59};  // error frames pass the id filters
  auto bus = open_socket_can(options, why);
  if (!bus) {
    SKIP_WITHOUT_BUS(why);
  }
  const int raw = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(if_nametoindex("vcan0"));
  ASSERT_EQ(bind(raw, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  const auto report = [raw](canid_t what) {
      can_frame error{};
      error.can_id = CAN_ERR_FLAG | what;
      error.can_dlc = CAN_ERR_DLC;
      return write(raw, &error, sizeof(error)) == static_cast<ssize_t>(sizeof(error));
    };
  std::vector<Frame> got;
  ASSERT_TRUE(report(CAN_ERR_BUSOFF));
  ASSERT_TRUE(bus->receive(got, 8, 1000));
  EXPECT_TRUE(bus->bus_off());
  ASSERT_TRUE(report(CAN_ERR_RESTARTED));
  ASSERT_TRUE(bus->receive(got, 8, 1000));
  EXPECT_FALSE(bus->bus_off());
  EXPECT_EQ(bus->error_frames(), 2u);
  EXPECT_TRUE(got.empty());
  close(raw);
}

TEST(SocketCan, MissingInterfaceSaysWhy)
{
  std::string why;
  SocketOptions options;
  options.channel = "nocan9";
  EXPECT_FALSE(open_socket_can(options, why));
  EXPECT_NE(why.find("nocan9"), std::string::npos);
  EXPECT_EQ(adapter_lost("nocan9"), 0u);
}

TEST_F(DriverTest, ReceiveTimingCountsBatchesAndTimesOnFrame)
{
  options.rx_batch = 2;
  std::atomic<int> got{0};
  auto driver = make({}, [&got](const Frame &) {
        std::this_thread::sleep_for(milliseconds(2));
        ++got;
    });
  driver->start();
  wire.with([this] {wire.incoming = {frame(1), frame(2), frame(3), frame(4), frame(5)};});
  wire.changed.notify_all();
  ASSERT_TRUE(eventually([&got] {return got == 5;}));
  const RxTiming rx = driver->stats().rx;
  EXPECT_GE(rx.batches, 1u);
  EXPECT_GE(rx.batch_full, 1u);
  EXPECT_LE(rx.batch_p99, 3u);
  EXPECT_GE(rx.backlog_max, 2u);
  EXPECT_GE(rx.on_frame_us_p50, 1000.0);
  EXPECT_GE(rx.on_frame_us_max, rx.on_frame_us_p50);
  EXPECT_GE(rx.gap_us_max, 1000.0);  // the two frames of a batch take 4 ms
}

TEST_F(DriverTest, ReceiveTimingOffMeasuresNothing)
{
  options.rx_timing = false;
  std::atomic<int> got{0};
  auto driver = make({}, [&got](const Frame &) {++got;});
  driver->start();
  wire.with([this] {wire.incoming = {frame(1), frame(2)};});
  wire.changed.notify_all();
  ASSERT_TRUE(eventually([&got] {return got == 2;}));
  const RxTiming rx = driver->stats().rx;
  EXPECT_EQ(rx.batches, 0u);
  EXPECT_EQ(rx.on_frame_us_max, 0.0);
  EXPECT_EQ(rx.gap_us_max, 0.0);
}

TEST_F(DriverTest, ReceiveThreadPinsItselfToTheCpusAsked)
{
  const auto allowed = thread_affinity();
  ASSERT_FALSE(allowed.empty());
  options.rx_cpus = {allowed.back()};
  std::mutex m;
  std::vector<int> seen;
  auto driver = make({}, [&](const Frame &) {
        std::lock_guard<std::mutex> lock(m);
        seen = thread_affinity();
    });
  driver->start();
  wire.with([this] {wire.incoming = {frame(1)};});
  wire.changed.notify_all();
  ASSERT_TRUE(eventually([&] {std::lock_guard<std::mutex> lock(m); return !seen.empty();}));
  {
    std::lock_guard<std::mutex> lock(m);
    EXPECT_EQ(seen, (std::vector<int>{allowed.back()}));
  }
  EXPECT_EQ(driver->stats().rx_cpus, (std::vector<int>{allowed.back()}));
  EXPECT_TRUE(driver->stats().tx_cpus.empty());
  EXPECT_EQ(thread_affinity(), allowed);  // the caller was not pinned
}

TEST_F(DriverTest, SendThreadPinsItselfToTheCpusAsked)
{
  const auto allowed = thread_affinity();
  ASSERT_FALSE(allowed.empty());
  options.tx_cpus = {allowed.front()};
  auto driver = make();
  driver->start();
  ASSERT_TRUE(driver->send(frame(1, 5), Kind::kEvent));
  ASSERT_TRUE(eventually([this] {return !wire.sent_copy().empty();}));
  EXPECT_EQ(wire.with([this] {return wire.send_affinity;}), (std::vector<int>{allowed.front()}));
  EXPECT_EQ(driver->stats().tx_cpus, (std::vector<int>{allowed.front()}));
  EXPECT_TRUE(driver->stats().rx_cpus.empty());
}

TEST_F(DriverTest, NoCpusMeansNoPinning)
{
  auto driver = make();
  driver->start();
  ASSERT_TRUE(driver->send(frame(1, 5), Kind::kEvent));
  ASSERT_TRUE(eventually([this] {return !wire.sent_copy().empty();}));
  EXPECT_EQ(wire.with([this] {return wire.send_affinity;}), thread_affinity());
  EXPECT_TRUE(driver->stats().rx_cpus.empty());
  EXPECT_TRUE(driver->stats().tx_cpus.empty());
}

TEST_F(DriverTest, RefusedPinningOnlyWarnsAndRunsUnpinned)
{
  options.rx_cpus = {cpu_count() + 1000};
  options.tx_cpus = {cpu_count() + 1000};
  std::atomic<int> got{0};
  auto driver = make({}, [&got](const Frame &) {++got;});
  driver->start();
  wire.with([this] {wire.incoming = {frame(1)};});
  wire.changed.notify_all();
  ASSERT_TRUE(eventually([&got] {return got == 1;}));
  ASSERT_TRUE(eventually([this] {return logged("receive thread could not be pinned");}));
  EXPECT_TRUE(logged("send thread could not be pinned"));
  EXPECT_TRUE(driver->stats().rx_cpus.empty());
  EXPECT_TRUE(driver->stats().tx_cpus.empty());
}
