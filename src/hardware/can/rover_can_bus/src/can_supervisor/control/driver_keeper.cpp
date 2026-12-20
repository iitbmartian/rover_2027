// DriverKeeper: configure, activate, recover after a pause, and give up after the tries.
#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"

#include <limits>
#include <string>

namespace rover_can_bus::supervisor
{

namespace
{

constexpr double kNever = -std::numeric_limits<double>::infinity();

}  // namespace

const char * step_name(Step step)
{
  return step == Step::kConfigure ? "configure" : "activate";
}

DriverKeeper::DriverKeeper(KeeperOptions options)
: options_(options), done_at_(kNever), not_before_(kNever)
{
}

std::string DriverKeeper::note() const
{
  switch (phase_) {
    case Phase::kStarting:
      return kBringingUp;
    case Phase::kStopped:
      return left_alone_ ? "left inactive" : "stopped by command";
    case Phase::kGaveUp:
      return "gave up after " + std::to_string(retries_) + " tries";
    default:
      break;
  }
  if (retries_ == 0) {
    return "";
  }
  const std::string of = std::to_string(options_.max_retries);
  return "recovering, try " + std::to_string(retries_ + 1) + " of " + of;
}

void DriverKeeper::stop_on_purpose()
{
  phase_ = Phase::kStopped;
  left_alone_ = false;
}

void DriverKeeper::start_wanted()
{
  phase_ = Phase::kStarting;
  left_alone_ = false;
  own_inactive_ = true;  // an inactive driver is to be activated now
  retries_ = 0;
  not_before_ = kNever;
  active_at_.reset();
}

std::optional<Step> DriverKeeper::decide(
  double now, const std::string & state, double state_time, bool confirmed, bool may_start)
{
  if (held_ || pending_ || phase_ == Phase::kStopped || phase_ == Phase::kGaveUp) {
    return std::nullopt;
  }
  if (state_time < done_at_ || now < not_before_) {
    return std::nullopt;
  }
  if (state == "active") {
    on_active(now, confirmed);
    return std::nullopt;
  }
  if (state != "unconfigured" && state != "inactive") {
    return std::nullopt;
  }
  if (!may_act(now, state, may_start)) {
    return std::nullopt;
  }
  pending_ = state == "unconfigured" ? Step::kConfigure : Step::kActivate;
  return pending_;
}

void DriverKeeper::done(Step step, bool ok, double now)
{
  pending_.reset();
  done_at_ = now;
  if (ok) {
    own_inactive_ = step == Step::kConfigure;
    return;
  }
  ++retries_;
  not_before_ = now + options_.recover_after;
  if (retries_ >= options_.max_retries) {
    phase_ = Phase::kGaveUp;
  }
}

void DriverKeeper::on_active(double now, bool confirmed)
{
  falls_.reset();
  own_inactive_ = false;
  retries_ = 0;
  if (phase_ != Phase::kStarting) {
    return;
  }
  if (!active_at_) {
    active_at_ = now;
  }
  if (confirmed || now - *active_at_ >= options_.confirm_timeout) {
    phase_ = Phase::kUp;
  }
}

bool DriverKeeper::may_act(double now, const std::string & state, bool may_start)
{
  if (state == "inactive" && !own_inactive_) {  // somebody deactivated it
    if (phase_ == Phase::kStarting) {
      phase_ = Phase::kStopped;
      left_alone_ = true;
    }
    return false;
  }
  if (phase_ == Phase::kStarting) {
    return may_start;
  }
  if (!options_.recover) {
    return false;
  }
  if (!falls_) {
    falls_ = now;
  }
  return now - *falls_ >= options_.recover_after;
}

}  // namespace rover_can_bus::supervisor
