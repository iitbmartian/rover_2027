// The command timeout of the simulator's effort controllers.
#include <gtest/gtest.h>

#include "rover_gazebo/command_watchdog.hpp"

using rover_gazebo::CommandWatchdog;

TEST(CommandWatchdog, NothingIsAppliedBeforeTheFirstCommand)
{
  CommandWatchdog watchdog;
  watchdog.reset(0.5, 3);  // three arrived before it was activated
  EXPECT_FALSE(watchdog.fresh(3, 10.0));
}

TEST(CommandWatchdog, ACommandIsAppliedUntilItIsOlderThanTheTimeout)
{
  CommandWatchdog watchdog;
  watchdog.reset(0.5, 0);
  EXPECT_TRUE(watchdog.fresh(1, 10.0));
  EXPECT_TRUE(watchdog.fresh(1, 10.5));
  EXPECT_FALSE(watchdog.fresh(1, 10.501));
  EXPECT_FALSE(watchdog.fresh(1, 60.0));
}

TEST(CommandWatchdog, ANewCommandIsAppliedAgain)
{
  CommandWatchdog watchdog;
  watchdog.reset(0.5, 0);
  EXPECT_TRUE(watchdog.fresh(1, 1.0));
  EXPECT_FALSE(watchdog.fresh(1, 3.0));
  EXPECT_TRUE(watchdog.fresh(2, 3.001));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
