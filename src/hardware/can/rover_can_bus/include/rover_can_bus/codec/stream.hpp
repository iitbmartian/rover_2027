// Whether a board that has to be told to send is sending. No ROS. Times in s.
#pragma once

#include <optional>

namespace rover_can_bus::codec
{

// The board streams readings only after it was sent its start message. It counts as streaming while
// its last two readings are no further apart than the timeout and the newer one no older: a single
// answer to a sensor check is not a stream.
class Stream
{
public:
  explicit Stream(double timeout = 0.5)
  : timeout_(timeout) {}

  void reading(double now)
  {
    before_ = last_;
    last_ = now;
  }

  bool running(double now) const
  {
    return before_ && now - *last_ <= timeout_ && *last_ - *before_ <= timeout_;
  }

private:
  double timeout_;
  std::optional<double> last_, before_;
};

}  // namespace rover_can_bus::codec
