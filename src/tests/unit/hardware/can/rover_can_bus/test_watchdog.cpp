#include <gtest/gtest.h>

#include "rover_can_bus/can_bus/queue/command_watchdog.hpp"

using rover_can_bus::CommandWatchdog;
using rover_can_bus::Frame;
using rover_can_bus::SafeRule;

namespace
{

// id 1 is made safe from the start, id 2 only once it was used
CommandWatchdog make()
{
  SafeRule always;
  always.safe.id = 1;
  SafeRule after_use;
  after_use.safe.id = 2;
  after_use.at_start = false;
  return CommandWatchdog(100, {always, after_use});
}

std::string ids(const std::vector<Frame> & frames)
{
  std::string out;
  for (const auto & frame : frames) {
    out += std::to_string(frame.id) + " ";
  }
  return out;
}

}  // namespace

TEST(Watchdog, AtStartOnceThenEveryTimeout)
{
  auto watchdog = make();
  EXPECT_EQ(ids(watchdog.due(1000)), "1 ");
  EXPECT_EQ(ids(watchdog.due(1099)), "");
  EXPECT_EQ(ids(watchdog.due(1100)), "1 ");
}

TEST(Watchdog, FedCommandIsQuietUntilSilent)
{
  auto watchdog = make();
  watchdog.fed(1, 0);
  watchdog.fed(2, 0);
  watchdog.fed(7, 0);  // no rule
  EXPECT_EQ(ids(watchdog.due(99)), "");
  watchdog.fed(1, 99);
  EXPECT_EQ(ids(watchdog.due(100)), "2 ");
  EXPECT_EQ(ids(watchdog.due(199)), "1 ");
  EXPECT_EQ(ids(watchdog.due(200)), "2 ");
}

TEST(Watchdog, AllSafeAndReset)
{
  auto watchdog = make();
  EXPECT_EQ(ids(watchdog.all_safe()), "1 ");
  watchdog.fed(2, 0);
  EXPECT_EQ(ids(watchdog.all_safe()), "1 2 ");
  watchdog.reset();
  EXPECT_EQ(ids(watchdog.all_safe()), "1 ");
  EXPECT_EQ(ids(watchdog.due(1)), "1 ");
}

TEST(Watchdog, ForgottenIdIsQuietUntilFedAgain)
{
  auto watchdog = make();
  watchdog.fed(2, 0);
  watchdog.forget(1);
  watchdog.forget(2);
  watchdog.forget(7);  // no rule
  EXPECT_EQ(ids(watchdog.due(1000)), "");
  EXPECT_EQ(ids(watchdog.all_safe()), "");  // forgotten ids get no safe frame, as in due()
  watchdog.fed(1, 1000);
  EXPECT_EQ(ids(watchdog.due(1100)), "1 ");
  watchdog.forget(1);
  watchdog.reset();
  EXPECT_EQ(ids(watchdog.due(2000)), "1 ");
}

TEST(Watchdog, AllSafeSkipsForgottenIds)
{
  auto watchdog = make();
  watchdog.fed(2, 0);
  watchdog.forget(1);
  watchdog.forget(2);
  EXPECT_EQ(ids(watchdog.all_safe()), "");
  watchdog.fed(1, 0);
  EXPECT_EQ(ids(watchdog.all_safe()), "1 ");
}
