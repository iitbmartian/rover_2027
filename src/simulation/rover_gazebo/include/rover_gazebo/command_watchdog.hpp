// Is the newest command still young enough to be applied? No ROS.
#pragma once

#include <cstdint>
#include <optional>

namespace rover_gazebo
{

class CommandWatchdog
{
public:
  void reset(double timeout, std::uint64_t received)
  {
    timeout_ = timeout;
    seen_ = received;
    last_.reset();
  }

  // `received` counts the commands so far, `now` is in seconds and never goes back. False until
  // the first command, and once the last one is older than the timeout.
  bool fresh(std::uint64_t received, double now)
  {
    if (received != seen_) {
      seen_ = received;
      last_ = now;
    }
    return last_.has_value() && now - *last_ <= timeout_;
  }

private:
  double timeout_ = 0.0;
  std::uint64_t seen_ = 0;
  std::optional<double> last_;
};

}  // namespace rover_gazebo
