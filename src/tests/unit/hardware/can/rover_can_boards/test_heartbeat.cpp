// HeartbeatSource and HeartbeatCheck: the numbers asked, the verdicts on recorded requests and
// replies (support/board_cases/heartbeats.yaml), ready and status.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_boards/heartbeat/heartbeat_source.hpp"

namespace
{

using rover_can_boards::HeartbeatCheck;
using rover_can_boards::HeartbeatReply;
using rover_can_boards::HeartbeatRules;
using rover_can_boards::HeartbeatSource;
using rover_can_bus::codec::Type;

// ---- the numbers of a request

TEST(HeartbeatSource, TheNumbersStayWithinZeroAndTheMaximum)
{
  HeartbeatSource source(252, 1);
  for (int i = 0; i < 1000; ++i) {
    source.next();
    const auto [first, second] = source.numbers();
    EXPECT_GE(first, 0.0);
    EXPECT_LE(first, 252.0);
    EXPECT_GE(second, 0.0);
    EXPECT_LE(second, 252.0);
  }
}

TEST(HeartbeatSource, TheMaximumItselfIsDrawn)
{
  HeartbeatSource source(3, 7);
  std::set<int> seen;
  for (int i = 0; i < 200; ++i) {
    source.next();
    seen.insert(static_cast<int>(source.numbers().first));
  }
  EXPECT_EQ(seen, (std::set<int>{0, 1, 2, 3}));
}

TEST(HeartbeatSource, ASeedGivesTheSameNumbersAndAnotherGivesOthers)
{
  HeartbeatSource a(255, 5);
  HeartbeatSource b(255, 5);
  HeartbeatSource c(255, 6);
  bool differs = false;
  for (int i = 0; i < 20; ++i) {
    a.next();
    b.next();
    c.next();
    EXPECT_EQ(a.numbers(), b.numbers());
    differs = differs || a.numbers() != c.numbers();
  }
  EXPECT_TRUE(differs);
}

TEST(HeartbeatSource, NoNumbersAreDrawnBeforeNext)
{
  HeartbeatSource source(255, 1);
  EXPECT_EQ(source.numbers(), (std::pair<double, double>{0.0, 0.0}));
}

TEST(HeartbeatSource, ANewMaximumHoldsFromTheNextNumbersOn)
{
  HeartbeatSource source(255, 2);
  source.set_value_max(1);
  for (int i = 0; i < 100; ++i) {
    source.next();
    EXPECT_LE(source.numbers().first, 1.0);
    EXPECT_LE(source.numbers().second, 1.0);
  }
}

// ---- the sum

TEST(HeartbeatCheck, TheSumIsCutToTheWidthOfTheReply)
{
  EXPECT_EQ(HeartbeatCheck::cut(300, Type::kUint16), 300);  // wheels and wrist
  EXPECT_EQ(HeartbeatCheck::cut(300, Type::kUint8), 44);    // the base adds into a uint8
  EXPECT_EQ(HeartbeatCheck::cut(510, Type::kUint8), 254);
  EXPECT_EQ(HeartbeatCheck::cut(300, Type::kUint32), 300);
}

// ---- recorded exchanges

HeartbeatRules wheel_rules(int64_t hash = 0)
{
  HeartbeatRules rules;
  rules.answers = true;
  rules.timeout = 0.2;
  rules.sum_type = Type::kUint16;
  rules.status_field = "state";
  rules.status_names = {
    "restarted", "limit_left", "limit_right", "steer_cut", "filter_fault", "motors_timed_out"};
  rules.ready = {
    {"protocol", "protocol_version", 1, "", true, "protocol version {value}"},
    {"configuration", "config_hash", hash, "", true, "flashed with another configuration"},
    {"fresh_start", "", 0, "restarted", true, "restarted"}};
  return rules;
}

HeartbeatReply wheel_reply(int64_t sum, int64_t state = 0, int64_t hash = 0)
{
  return {true, {{"sum", sum}, {"state", state}, {"protocol_version", 1}, {"config_hash", hash}}};
}

HeartbeatReply sum_reply(int64_t sum)
{
  return {true, {{"sum", sum}}};
}

// One request k of a recorded case: numbers 10 + k and 20, so a sum of 30 + k.
int64_t sum_of(int k) {return 30 + k;}

TEST(HeartbeatCheck, RightRepliesTurnTheBoardReadyWithTheDelayOfTheNewestOne)
{
  HeartbeatCheck check(wheel_rules());
  for (int k = 0; k < 6; ++k) {
    check.request_sent(sum_of(k), 0.1 * k);
    EXPECT_TRUE(check.reply(wheel_reply(sum_of(k)), 0.1 * k + 0.02));
  }
  const auto report = check.report(0.52);
  EXPECT_TRUE(report.ready) << report.reason;
  EXPECT_EQ(report.wrong_replies, 0u);
  EXPECT_NEAR(report.delay, 0.02, 1e-9);
  EXPECT_NEAR(report.last_age, 0.0, 1e-9);
}

TEST(HeartbeatCheck, EveryReplyOneTooHighIsWrongAndTheBoardIsNeverReady)
{
  HeartbeatCheck check(wheel_rules());
  for (int k = 0; k < 9; ++k) {
    check.request_sent(sum_of(k), 0.1 * k);
    EXPECT_FALSE(check.reply(wheel_reply(sum_of(k) + 1), 0.1 * k + 0.02));
  }
  const auto report = check.report(0.9);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.reason, "wrong heartbeat reply");
  EXPECT_EQ(report.wrong_replies, 9u);
  EXPECT_TRUE(std::isnan(report.delay));
}

TEST(HeartbeatCheck, AReplyLateByOneRequestIsRight)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.00);
  for (int k = 1; k < 8; ++k) {
    check.request_sent(sum_of(k), 0.1 * k);
    EXPECT_TRUE(check.reply(wheel_reply(sum_of(k - 1)), 0.1 * k + 0.05)) << k;
  }
  const auto report = check.report(0.75);
  EXPECT_TRUE(report.ready) << report.reason;
  EXPECT_EQ(report.wrong_replies, 0u);
  EXPECT_NEAR(report.delay, 0.15, 1e-9);
}

TEST(HeartbeatCheck, AReplyLateByTwoRequestsIsWrong)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  check.request_sent(sum_of(1), 0.1);
  for (int k = 2; k < 9; ++k) {
    check.request_sent(sum_of(k), 0.1 * k);
    EXPECT_FALSE(check.reply(wheel_reply(sum_of(k - 2)), 0.1 * k + 0.05)) << k;
  }
  const auto report = check.report(0.85);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.wrong_replies, 7u);
}

TEST(HeartbeatCheck, NoReplyWhileRequestsGoOutIsNotReady)
{
  HeartbeatCheck check(wheel_rules());
  for (int k = 0; k < 9; ++k) {
    check.request_sent(sum_of(k), 0.1 * k);
  }
  const auto report = check.report(0.85);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.reason, "no heartbeat reply yet");
  EXPECT_TRUE(std::isnan(report.last_age));
}

TEST(HeartbeatCheck, TheBoardIsNotReadyWhenTheRepliesStopAndReadyAgainWithTheNextOne)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  check.reply(wheel_reply(sum_of(0)), 0.02);
  EXPECT_TRUE(check.report(0.2).ready);
  const auto late = check.report(0.3);
  EXPECT_FALSE(late.ready);
  EXPECT_EQ(late.reason, "no heartbeat for more than 0.2 s");
  check.request_sent(sum_of(1), 0.3);
  check.reply(wheel_reply(sum_of(1)), 0.32);
  EXPECT_TRUE(check.report(0.33).ready);
}

TEST(HeartbeatCheck, OneWrongReplyDoesNotChangeTheVerdictBeforeTheTimeout)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  check.reply(wheel_reply(sum_of(0)), 0.02);
  check.request_sent(sum_of(1), 0.1);
  EXPECT_FALSE(check.reply(wheel_reply(99), 0.12));
  EXPECT_TRUE(check.report(0.15).ready);
  const auto report = check.report(0.3);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.reason, "wrong heartbeat reply for more than 0.2 s");
  EXPECT_EQ(report.wrong_replies, 1u);
}

TEST(HeartbeatCheck, AShortReplyIsWrong)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  EXPECT_FALSE(check.reply({false, {}}, 0.02));
  EXPECT_EQ(check.report(0.03).wrong_replies, 1u);
}

TEST(HeartbeatCheck, AOneByteReplyHoldsTheLowByteOfTheSum)
{
  HeartbeatRules rules;
  rules.answers = true;
  rules.timeout = 0.2;
  rules.sum_type = Type::kUint8;
  HeartbeatCheck check(rules);
  check.request_sent(200 + 100, 0.0);  // the base: 300 comes back as 44
  EXPECT_TRUE(check.reply(sum_reply(44), 0.02));
  check.request_sent(200 + 101, 0.1);
  EXPECT_FALSE(check.reply(sum_reply(99), 0.12));
  EXPECT_EQ(check.report(0.13).wrong_replies, 1u);
}

TEST(HeartbeatCheck, TheWristSumNeedsBothBytes)
{
  HeartbeatRules rules;
  rules.answers = true;
  rules.timeout = 0.2;
  HeartbeatCheck check(rules);
  check.request_sent(200 + 201, 0.0);
  EXPECT_TRUE(check.reply(sum_reply(401), 0.02));
  EXPECT_TRUE(check.report(0.05).ready);
}

TEST(HeartbeatCheck, AnUnaskedHeartbeatKeepsTheBoardReadyForTheTimeoutOnly)
{
  HeartbeatRules rules;  // an ODrive: no request, every heartbeat counts
  rules.timeout = 0.5;
  HeartbeatCheck check(rules);
  EXPECT_FALSE(check.report(0.0).ready);
  for (int k = 0; k < 5; ++k) {
    EXPECT_TRUE(check.reply({true, {{"axis_state", 8}}}, 0.1 * k));
  }
  EXPECT_TRUE(check.report(0.8).ready);
  const auto gone = check.report(1.0);
  EXPECT_FALSE(gone.ready);
  EXPECT_EQ(gone.reason, "no heartbeat for more than 0.5 s");
  EXPECT_TRUE(std::isnan(gone.delay));  // no request, no delay
}

TEST(HeartbeatCheck, AShortUnaskedHeartbeatIsWrong)
{
  HeartbeatRules rules;
  rules.timeout = 0.5;
  HeartbeatCheck check(rules);
  EXPECT_FALSE(check.reply({false, {}}, 0.0));
  EXPECT_EQ(check.report(0.1).wrong_replies, 1u);
}

// ---- ready and status

TEST(HeartbeatCheck, TheRestartedBitHoldsTheBoardNotReadyUntilItIsClear)
{
  HeartbeatCheck check(wheel_rules(46956));
  check.request_sent(sum_of(0), 0.0);
  check.reply(wheel_reply(sum_of(0), 0b1, 46956), 0.02);
  auto report = check.report(0.1);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.reason, "restarted");
  EXPECT_EQ(report.restarted, 1);
  EXPECT_EQ(report.flags, (std::vector<std::string>{"restarted"}));
  check.request_sent(sum_of(1), 1.0);
  check.reply(wheel_reply(sum_of(1), 0b0, 46956), 1.02);
  report = check.report(1.05);
  EXPECT_TRUE(report.ready) << report.reason;
  EXPECT_EQ(report.restarted, 0);
}

TEST(HeartbeatCheck, AnotherConfigHashIsNotReadyUntilTheRightOneComes)
{
  HeartbeatCheck check(wheel_rules(46956));
  check.request_sent(sum_of(0), 0.0);
  check.reply(wheel_reply(sum_of(0), 0, 47000), 0.02);
  const auto other = check.report(0.05);
  EXPECT_FALSE(other.ready);
  EXPECT_EQ(other.reason, "flashed with another configuration");
  EXPECT_EQ(other.config_hash, 47000);
  check.request_sent(sum_of(1), 0.1);
  check.reply(wheel_reply(sum_of(1), 0, 46956), 0.12);
  EXPECT_TRUE(check.report(0.13).ready);
}

TEST(HeartbeatCheck, AnotherProtocolVersionIsNamedInTheReason)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  HeartbeatReply reply = wheel_reply(sum_of(0));
  reply.fields["protocol_version"] = 3;
  check.reply(reply, 0.02);
  const auto report = check.report(0.05);
  EXPECT_FALSE(report.ready);
  EXPECT_EQ(report.reason, "protocol version 3");
  EXPECT_EQ(report.protocol_version, 3);
}

TEST(HeartbeatCheck, TheRulesAreKeptInOrderAndTheFirstThatFailsGivesTheReason)
{
  HeartbeatCheck check(wheel_rules(46956));
  check.request_sent(sum_of(0), 0.0);
  HeartbeatReply reply = wheel_reply(sum_of(0), 0b1, 1);
  reply.fields["protocol_version"] = 2;
  check.reply(reply, 0.02);
  EXPECT_EQ(check.report(0.05).reason, "protocol version 2");
}

TEST(HeartbeatCheck, EveryStatusBitThatIsSetIsAFlagByName)
{
  HeartbeatCheck check(wheel_rules());
  check.request_sent(sum_of(0), 0.0);
  check.reply(wheel_reply(sum_of(0), 0b101000), 0.02);
  EXPECT_EQ(
    check.report(0.05).flags, (std::vector<std::string>{"steer_cut", "motors_timed_out"}));
}

TEST(HeartbeatCheck, WhatTheBoardDoesNotReportIsMinusOne)
{
  HeartbeatRules rules;
  rules.timeout = 0.5;
  HeartbeatCheck check(rules);
  check.reply({true, {{"axis_state", 8}}}, 0.0);
  const auto report = check.report(0.1);
  EXPECT_EQ(report.restarted, -1);
  EXPECT_EQ(report.protocol_version, -1);
  EXPECT_EQ(report.config_hash, -1);
  EXPECT_TRUE(report.flags.empty());
}

TEST(HeartbeatCheck, ATimeoutThatIsNotAboveZeroIsRefused)
{
  HeartbeatRules rules;
  EXPECT_THROW(HeartbeatCheck{rules}, std::invalid_argument);
  rules.timeout = 0.2;
  HeartbeatCheck check(rules);
  EXPECT_THROW(check.set_timeout(0.0), std::invalid_argument);
  check.set_timeout(0.4);
  check.reply({true, {}}, 0.0);
  EXPECT_TRUE(check.report(0.3).ready);
}

}  // namespace
