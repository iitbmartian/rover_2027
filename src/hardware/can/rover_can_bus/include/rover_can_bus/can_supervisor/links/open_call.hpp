// OpenCall: one service request that may stay unanswered, dropped after a time limit.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>

namespace rover_can_bus::supervisor
{

/// The request a client has sent and not had answered, with a limit on how long it stays open.
/**
 * A request sent just after a service is discovered can be lost, and its future then never ends.
 * Whoever waits for it would wait forever, so the request is dropped after `limit` seconds and a
 * new one may be sent. A request is known by its id, as rclcpp's request id. Times are seconds of
 * any steady clock, passed in.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::OpenCall call(2.0);
 * call.start(7, 0.0, [](int64_t) {});
 * EXPECT_FALSE(call.expire(1.0));
 * EXPECT_TRUE(call.expire(2.5));
 * EXPECT_FALSE(call.is_open());
 * \endcode
 */
class OpenCall
{
public:
  using Lapse = std::function<void(int64_t call)>;

  /// `limit` in s.
  explicit OpenCall(double limit);

  /// Whether a request was started and still waits for its answer.
  bool is_open() const {return call_.has_value();}

  /// A request was sent; `on_lapse(call)` runs if it is dropped for taking too long.
  void start(int64_t call, double now, Lapse on_lapse);

  /// The request answered. False when it was dropped meanwhile: its answer is to be ignored.
  bool finish(int64_t call);

  /// Drops the request open longer than the limit; true when one was dropped.
  bool expire(double now);

private:
  double limit_;
  std::optional<int64_t> call_;
  double since_ = 0.0;
  Lapse on_lapse_;
};

}  // namespace rover_can_bus::supervisor
