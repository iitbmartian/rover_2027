#include "rover_can_bus/can_supervisor/links/bus_links.hpp"

#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "lifecycle_msgs/msg/transition.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

BusLinks::BusLinks(
  rclcpp::Node & node, const BusWatch & watch, const LinkLimits & limits,
  rclcpp::CallbackGroup::SharedPtr group)
: bus_(watch.bus),
  limits_(limits),
  state_(node.create_client<GetState>(watch.get_state_service, rclcpp::ServicesQoS(), group)),
  change_(
    node.create_client<ChangeState>(watch.change_state_service, rclcpp::ServicesQoS(), group)),
  control_(node.create_client<CanControl>(watch.control_service, rclcpp::ServicesQoS(), group)),
  asking_(limits.ask),
  changing_(limits.change)
{
}

void BusLinks::expire(double now)
{
  std::vector<std::function<void(bool)>> lapsed;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    asking_.expire(now);
    changing_.expire(now);
    lapsed.swap(lapsed_);
  }
  for (const auto & on_done : lapsed) {
    on_done(false);
  }
}

void BusLinks::ask_state(double now, std::function<void(const std::string &)> on_label)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (asking_.is_open() || !state_->service_is_ready()) {
    return;
  }
  const int64_t token = ++next_token_;
  const auto sent = state_->async_send_request(
    std::make_shared<GetState::Request>(),
    [this, token, on_label](rclcpp::Client<GetState>::SharedFuture future) {
      answered(token, future, on_label);
    });
  ask_request_ = sent.request_id;
  asking_.start(token, now, [this](int64_t) {state_->remove_pending_request(ask_request_);});
}

void BusLinks::change_state(double now, Step step, std::function<void(bool)> on_done)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!change_->service_is_ready()) {
    lock.unlock();
    on_done(false);
    return;
  }
  auto request = std::make_shared<ChangeState::Request>();
  using Id = lifecycle_msgs::msg::Transition;
  request->transition.id = step == Step::kConfigure ? Id::TRANSITION_CONFIGURE :
    Id::TRANSITION_ACTIVATE;
  const int64_t token = ++next_token_;
  const auto sent = change_->async_send_request(
    request, [this, token, on_done](rclcpp::Client<ChangeState>::SharedFuture future) {
      changed(token, future, on_done);
    });
  change_request_ = sent.request_id;
  changing_.start(
    token, now, [this, on_done](int64_t) {
      change_->remove_pending_request(change_request_);
      lapsed_.push_back(on_done);
    });
}

BusAnswer BusLinks::control(
  const std::string & action, const std::vector<std::string> & boards, double timeout)
{
  BusAnswer answer;
  answer.bus = bus_;
  if (!control_->wait_for_service(std::chrono::duration<double>(limits_.ready))) {
    answer.text = "the manager does not answer";
    return answer;
  }
  auto request = std::make_shared<CanControl::Request>();
  request->action = action;
  request->boards = boards;
  auto pending = control_->async_send_request(request);
  const auto wait = std::chrono::duration<double>(timeout);
  if (pending.future.wait_for(wait) != std::future_status::ready) {
    control_->remove_pending_request(pending.request_id);
    answer.text = "the manager gave no answer in " + fixed(timeout, 0) + " s";
    return answer;
  }
  const auto response = pending.future.get();
  answer.success = response->success;
  answer.text = response->message;
  return answer;
}

void BusLinks::give_up()
{
  state_->prune_pending_requests();
  change_->prune_pending_requests();
  control_->prune_pending_requests();
}

void BusLinks::answered(
  int64_t token, rclcpp::Client<GetState>::SharedFuture future,
  const std::function<void(const std::string &)> & on_label)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!asking_.finish(token)) {
      return;
    }
  }
  try {
    on_label(future.get()->current_state.label);
  } catch (const std::exception &) {
    return;
  }
}

void BusLinks::changed(
  int64_t token, rclcpp::Client<ChangeState>::SharedFuture future,
  const std::function<void(bool)> & on_done)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!changing_.finish(token)) {
      return;
    }
  }
  bool success = false;
  try {
    success = future.get()->success;
  } catch (const std::exception &) {
    success = false;
  }
  on_done(success);
}

}  // namespace rover_can_bus::supervisor
