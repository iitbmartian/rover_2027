// BusLinks: the ROS clients of one bus: its driver's lifecycle services and its manager's control
// service.
#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_supervisor/control/command_plan.hpp"
#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"
#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/can_supervisor/links/open_call.hpp"
#include "rover_msgs/srv/can_control.hpp"

namespace rover_can_bus::supervisor
{

/// How long a request waits, all in s.
struct LinkLimits
{
  double ask = 0.0;     ///< a GetState request stays open
  double change = 0.0;  ///< a ChangeState request stays open
  double ready = 0.0;   ///< a command waits for the manager's service to appear
};

/// GetState and ChangeState of one driver and CanControl of its manager.
/**
 * ask_state and change_state never block. A request that gets no answer is dropped by expire, and
 * the caller hears a failure, so one lost in discovery does not stop the driver from being asked
 * again. control blocks until the manager answers, so it is called from a callback of a
 * multi-threaded executor, never from the one that serves the answer. The answers arrive on the
 * threads of the executor; the callbacks given in run there.
 *
 * \code{.cpp}
 * // inside the node's constructor, `watch` from SupervisorParameters:
 * rover_can_bus::supervisor::BusLinks links(*this, watch, {2.0, 10.0, 2.0}, group);
 * links.expire(steady_now());
 * links.ask_state(steady_now(), [](const std::string & label) {use(label);});
 * \endcode
 */
class BusLinks
{
public:
  BusLinks(
    rclcpp::Node & node, const BusWatch & watch, const LinkLimits & limits,
    rclcpp::CallbackGroup::SharedPtr group);

  /// Drops the requests that stayed open too long; call it before each ask_state. A dropped
  /// ChangeState calls its `on_done(false)`.
  void expire(double now);

  /// Asks the driver for its lifecycle state; `on_label(label)` is called with its answer.
  /// Nothing is sent while the previous question is open or the service is absent.
  void ask_state(double now, std::function<void(const std::string &)> on_label);

  /// Asks the driver to configure or activate; `on_done(success)` when it answered, or
  /// `on_done(false)` when it did not within the limit or the service is absent.
  void change_state(double now, Step step, std::function<void(bool)> on_done);

  /// Forwards a command to the manager and waits at most `timeout` s for its answer.
  BusAnswer control(
    const std::string & action, const std::vector<std::string> & boards, double timeout);

  /// Forgets every request that waits for an answer.
  void give_up();

private:
  using GetState = lifecycle_msgs::srv::GetState;
  using ChangeState = lifecycle_msgs::srv::ChangeState;
  using CanControl = rover_msgs::srv::CanControl;

  void answered(
    int64_t token, rclcpp::Client<GetState>::SharedFuture future,
    const std::function<void(const std::string &)> & on_label);
  void changed(
    int64_t token, rclcpp::Client<ChangeState>::SharedFuture future,
    const std::function<void(bool)> & on_done);

  std::string bus_;
  LinkLimits limits_;
  rclcpp::Client<GetState>::SharedPtr state_;
  rclcpp::Client<ChangeState>::SharedPtr change_;
  rclcpp::Client<CanControl>::SharedPtr control_;

  std::mutex mutex_;  // guards what follows
  OpenCall asking_;
  OpenCall changing_;
  int64_t next_token_ = 0;
  int64_t ask_request_ = 0;
  int64_t change_request_ = 0;
  std::vector<std::function<void(bool)>> lapsed_;
};

}  // namespace rover_can_bus::supervisor
