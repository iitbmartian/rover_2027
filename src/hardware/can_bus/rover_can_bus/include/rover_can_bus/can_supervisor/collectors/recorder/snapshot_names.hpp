// SnapshotNames: the folder and the time stamp of a snapshot.
#pragma once

#include <string>

namespace rover_can_bus::supervisor
{

/// The names a snapshot takes from the machine. Holds no state.
/**
 * \code{.cpp}
 * EXPECT_EQ(rover_can_bus::supervisor::SnapshotNames::folder("/var/log/can"), "/var/log/can");
 * EXPECT_EQ(rover_can_bus::supervisor::SnapshotNames::stamp().size(), 19u);  // 2026-12-09_10-00-00
 * \endcode
 */
class SnapshotNames
{
public:
  /// `path` with a leading `~` replaced by the home folder; unchanged when it has none or HOME
  /// is not set.
  static std::string folder(const std::string & path);

  /// The local time as `%Y-%m-%d_%H-%M-%S`.
  static std::string stamp();
};

}  // namespace rover_can_bus::supervisor
