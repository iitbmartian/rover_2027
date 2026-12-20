// BoardCollector: rates against the class file, heartbeat reply fields, last decoded values.
#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "fakes/frame_bytes.hpp"
#include "fakes/wheel_layout.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_collector.hpp"

namespace
{

using fakes::motors_bytes;
using fakes::reply_bytes;
using fakes::sensors_bytes;
using rover_can_bus::supervisor::BoardCollector;
using rover_can_bus::supervisor::BoardOptions;
using rover_can_bus::supervisor::BoardPlan;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::Report;

const BoardOptions kOptions{2.0, 0.8, 0.05, 30.0};
constexpr int kHash = 0xA1B2;  // what the launch gives fr: any 16 bit number

std::string hex4(int value)
{
  char text[8];
  std::snprintf(text, sizeof(text), "0x%04x", value);
  return text;
}

BoardCollector collector(const std::string & name = "fr")
{
  BoardPlan plan;
  plan.name = name;
  plan.node_id = 1;
  plan.layout = fakes::wheel_layout();
  if (name == "fr") {
    plan.expected_hash = kHash;
  }
  return BoardCollector({plan}, kOptions);
}

// Sensor frames at `rate` Hz for `seconds`, from t = 0.
double feed(
  BoardCollector & c, double seconds, double rate = 50.0,
  const std::vector<uint8_t> & data = sensors_bytes())
{
  for (int i = 0; i < static_cast<int>(seconds * rate); ++i) {
    c.take("fr", "rx", 4, data, i / rate);
  }
  return seconds;
}

Report detail(
  BoardCollector & c, double now, const std::string & state = "healthy", double delay = 0.002)
{
  return c.detail("fr", state, delay, now);
}

TEST(BoardCollector, the_expected_rate_is_one_over_the_period_of_the_class)
{
  BoardCollector c = collector();
  const double now = feed(c, 3.0);
  const Report report = detail(c, now);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.values.text("sensors.rate"), "50.0 Hz of 50 Hz");
}

TEST(BoardCollector, a_rate_below_the_fraction_is_a_warning)
{
  BoardCollector c = collector();
  const double now = feed(c, 3.0, 20.0);
  const Report report = detail(c, now);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "sensors 20 of 50 Hz");
}

TEST(BoardCollector, no_rate_is_judged_before_the_window_has_passed)
{
  BoardCollector c = collector();
  const double now = feed(c, 1.0, 20.0);
  EXPECT_EQ(detail(c, now).level, Level::kOk);
}

TEST(BoardCollector, a_lost_board_is_not_judged_by_rate)
{
  BoardCollector c = collector();
  feed(c, 1.0, 20.0);
  EXPECT_EQ(detail(c, 10.0, "lost").level, Level::kOk);
}

TEST(BoardCollector, the_last_decoded_values_with_their_range)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 4, sensors_bytes(100, 0, -500, 1000), 0.0);
  c.take("fr", "rx", 4, sensors_bytes(100, 0, 2000, 15000), 0.02);
  c.take("fr", "rx", 4, sensors_bytes(100, 0, 1000, 5000), 0.04);
  const Report report = detail(c, 0.05);
  EXPECT_EQ(report.values.text("sensors.drive_velocity"), "1 rad/s (min -0.5, max 2)");
  EXPECT_EQ(report.values.text("sensors.steer_angle"), "0.5 rad (min 0.1, max 1.5)");
  EXPECT_EQ(report.values.text("sensors.drive_current"), "1 A (min 1, max 1)");
}

TEST(BoardCollector, an_unknown_marker_is_not_a_value)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 4, sensors_bytes(100, 0, -32768), 0.0);
  EXPECT_FALSE(detail(c, 0.01).values.has("sensors.drive_velocity"));
}

TEST(BoardCollector, a_frame_of_another_length_is_ignored)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 4, {0x00, 0x01}, 0.0);
  EXPECT_FALSE(detail(c, 0.01).values.has("sensors.drive_current"));
}

TEST(BoardCollector, the_heartbeat_reply_fields_are_shown)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 6, reply_bytes(0, 1, kHash, 9, 2), 1.0);
  const Report report = detail(c, 1.1);
  EXPECT_EQ(report.values.text("heartbeat_reply.last_sequence"), "9");
  EXPECT_EQ(report.values.text("heartbeat_reply.overflows"), "2");
  EXPECT_EQ(
    report.values.text("heartbeat_reply.config_hash"), hex4(kHash) + " (the launch has the same)");
}

TEST(BoardCollector, a_config_hash_that_differs_from_the_launch_is_a_warning)
{
  BoardCollector c = collector();
  const int wrong = (kHash + 1) & 0xFFFF;
  c.take("fr", "rx", 6, reply_bytes(0, 1, wrong), 1.0);
  const Report report = detail(c, 1.1);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(
    report.text,
    "config_hash " + hex4(wrong) + ", the launch has " + hex4(kHash) +
    ": restart the node or reflash the board");
  EXPECT_NE(report.values.text("heartbeat_reply.config_hash").find("differs"), std::string::npos);
}

TEST(BoardCollector, restarts_are_counted_from_the_restarted_bit_and_age_out)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 6, reply_bytes(0), 1.0);
  c.take("fr", "rx", 6, reply_bytes(1), 2.0);  // restarted set
  c.take("fr", "rx", 6, reply_bytes(1), 2.1);  // still set: the same restart
  c.take("fr", "rx", 6, reply_bytes(0), 3.0);
  c.take("fr", "rx", 6, reply_bytes(1), 4.0);
  EXPECT_EQ(c.restarts_recent("fr", 5.0), 2);
  EXPECT_EQ(detail(c, 5.0).values.text("restarts"), "2");
  EXPECT_EQ(c.restarts_recent("fr", 40.0), 0);
}

TEST(BoardCollector, the_heartbeat_latency_over_the_limit_is_a_warning)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 4, sensors_bytes(), 0.9);
  const Report report = detail(c, 1.0, "healthy", 0.08);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "heartbeat reply took 80 ms");
  EXPECT_EQ(report.values.text("heartbeat_latency_ms"), "80.0");
  EXPECT_FALSE(detail(c, 1.0, "healthy", -1.0).values.has("heartbeat_latency_ms"));
}

TEST(BoardCollector, the_sequence_lag_compares_the_sent_and_the_reported_sequence)
{
  BoardCollector c = collector();
  c.take("fr", "tx", 9, motors_bytes(100, 0, 30), 1.0);
  c.take("fr", "rx", 6, reply_bytes(0, 1, kHash, 25), 1.0);
  EXPECT_EQ(detail(c, 1.1).values.text("sequence_lag"), "5");
  c.take("fr", "tx", 9, motors_bytes(100, 0, 3), 1.2);  // the counter wrapped
  EXPECT_EQ(detail(c, 1.3).values.text("sequence_lag"), std::to_string((3 - 25 + 256) % 256));
}

TEST(BoardCollector, a_board_that_was_never_heard_shows_nothing_to_judge)
{
  BoardCollector c = collector();
  const Report report = detail(c, 1.0);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.text, "");
  EXPECT_TRUE(report.values.empty());
}

TEST(BoardCollector, a_board_that_is_not_planned_is_ignored)
{
  BoardCollector c = collector();
  c.take("nobody", "rx", 4, sensors_bytes(), 0.0);
  const Report report = c.detail("nobody", "healthy", 0.0, 1.0);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.text, "");
  EXPECT_TRUE(report.values.empty());
}

TEST(BoardCollector, new_options_judge_the_next_detail)
{
  BoardCollector c = collector();
  c.take("fr", "rx", 4, sensors_bytes(), 0.9);
  EXPECT_EQ(detail(c, 1.0, "healthy", 0.002).level, Level::kOk);
  c.set_options(BoardOptions{2.0, 0.8, 0.001, 30.0});
  EXPECT_EQ(detail(c, 1.0, "healthy", 0.002).text, "heartbeat reply took 2 ms");
}

}  // namespace
