// OpenCall: a request that gets no answer is dropped after its limit, and a late answer ignored.
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "rover_can_bus/can_supervisor/links/open_call.hpp"

namespace
{

using rover_can_bus::supervisor::OpenCall;

TEST(OpenCall, a_call_stays_open_until_its_limit_then_is_dropped_once)
{
  std::vector<int64_t> dropped;
  OpenCall call(2.0);
  call.start(1, 10.0, [&dropped](int64_t id) {dropped.push_back(id);});
  EXPECT_TRUE(call.is_open());
  EXPECT_FALSE(call.expire(12.0));  // exactly the limit: still waiting
  EXPECT_TRUE(call.expire(12.1));
  EXPECT_EQ(dropped, std::vector<int64_t>{1});
  EXPECT_FALSE(call.is_open());
  EXPECT_FALSE(call.expire(99.0));
  EXPECT_EQ(dropped, std::vector<int64_t>{1});
}

TEST(OpenCall, an_answer_closes_the_call_and_nothing_is_dropped_later)
{
  std::vector<int64_t> dropped;
  OpenCall call(2.0);
  call.start(1, 0.0, [&dropped](int64_t id) {dropped.push_back(id);});
  EXPECT_TRUE(call.finish(1));
  EXPECT_FALSE(call.is_open());
  EXPECT_FALSE(call.expire(50.0));
  EXPECT_TRUE(dropped.empty());
}

TEST(OpenCall, the_late_answer_of_a_dropped_call_is_ignored)
{
  OpenCall call(1.0);
  call.start(1, 0.0, [](int64_t) {});
  call.expire(5.0);
  call.start(2, 5.0, [](int64_t) {});
  EXPECT_FALSE(call.finish(1));
  EXPECT_TRUE(call.is_open());  // the new call is still waiting for its own answer
  EXPECT_TRUE(call.finish(2));
}

TEST(OpenCall, a_call_that_never_started_is_not_open)
{
  OpenCall call(1.0);
  EXPECT_FALSE(call.is_open());
  EXPECT_FALSE(call.expire(10.0));
  EXPECT_FALSE(call.finish(99));
}

}  // namespace
