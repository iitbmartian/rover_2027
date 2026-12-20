// SnapshotNames: the home folder in a path and the time stamp of a snapshot.
#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_names.hpp"

namespace
{

using rover_can_bus::supervisor::SnapshotNames;

TEST(SnapshotNames, a_path_without_a_tilde_stays_as_it_is)
{
  EXPECT_EQ(SnapshotNames::folder("/var/log/can"), "/var/log/can");
  EXPECT_EQ(SnapshotNames::folder("relative/dir"), "relative/dir");
}

TEST(SnapshotNames, a_leading_tilde_is_the_home_folder)
{
  setenv("HOME", "/home/rover", 1);
  EXPECT_EQ(SnapshotNames::folder("~/.ros/can_log"), "/home/rover/.ros/can_log");
  EXPECT_EQ(SnapshotNames::folder("~"), "/home/rover");
  EXPECT_EQ(SnapshotNames::folder("~other/dir"), "~other/dir");
}

TEST(SnapshotNames, the_stamp_is_a_date_and_a_time_that_a_folder_name_may_hold)
{
  const std::string stamp = SnapshotNames::stamp();
  ASSERT_EQ(stamp.size(), 19u);
  EXPECT_EQ(stamp[4], '-');
  EXPECT_EQ(stamp[10], '_');
  EXPECT_EQ(stamp[13], '-');
}

}  // namespace
