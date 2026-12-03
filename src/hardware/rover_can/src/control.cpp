#include "rover_can/control.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace rover_can
{
namespace
{

void in_range(const std::string & parameter, double value, bool zero_allowed)
{
  if (!std::isfinite(value) || value < 0.0 || (!zero_allowed && value == 0.0) || value > 1e3) {
    throw std::invalid_argument(
            parameter + ": " + std::to_string(value) +
            (zero_allowed ? " is not in 0 to 1000" : " is not above zero (and at most 1000)"));
  }
}

}  // namespace

std::set<std::string> split_names(const std::string & list)
{
  std::set<std::string> names;
  std::string name;
  for (const char c : list + ",") {
    if (c == ',') {
      if (!name.empty()) {
        names.insert(name);
      }
      name.clear();
    } else if (c != ' ') {
      name += c;
    }
  }
  return names;
}

std::string join_names(const std::vector<std::string> & names)
{
  std::string text;
  for (const auto & name : names) {
    text += (text.empty() ? "" : ",") + name;
  }
  return text;
}

Controller::Controller(
  const ControlOptions & options, std::vector<std::string> boards, DriverLinks & links, Note note)
: options_(options), boards_(std::move(boards)), links_(links), note_(std::move(note))
{
  in_range("control_timeout", options.timeout, false);
  in_range("restart_pause", options.restart_pause, true);
  in_range("reapply_period", options.reapply_period, false);
}

std::string Controller::unknown(const std::vector<std::string> & boards) const
{
  std::vector<std::string> wrong;
  for (const auto & name : boards) {
    if (std::find(boards_.begin(), boards_.end(), name) == boards_.end()) {
      wrong.push_back(name);
    }
  }
  return wrong.empty() ? "" : "no such board: " + join_names(wrong) + " (boards: " +
         join_names(boards_) + ")";
}

void Controller::command(
  const std::string & action, const std::vector<std::string> & boards, double now, Done done)
{
  now_ = now;
  if (action != "start" && action != "stop" && action != "restart") {
    done(false, "unknown action '" + action + "': start, stop, restart or status");
    return;
  }
  const std::string wrong = unknown(boards);
  if (!wrong.empty()) {
    done(false, wrong);
    return;
  }
  if (done_) {
    done(false, "busy with " + what_);
    return;
  }
  done_ = std::move(done);
  what_ = action + " " + (boards.empty() ? "of the whole stack" : "of " + join_names(boards));
  const Then good = [this]() {finish(true, what_ + " done");};

  if (boards.empty()) {
    if (action == "stop") {
      stop_stack(good);
    } else if (action == "start") {
      start_stack(good);
    } else {
      stop_stack([this, good]() {pause([this, good]() {start_stack(good);});});
    }
  } else if (action == "restart") {
    gate(
      boards, false, [this, boards, good]() {
        pause([this, boards, good]() {gate(boards, true, good);});
      });
  } else {
    gate(boards, action == "start", good);
  }
}

void Controller::stop_stack(Then then)
{
  links_.get_state(
    answer<std::optional<StackState>>(
      [this, then](std::optional<StackState> state) {
        if (!state || *state == StackState::kOther) {
          finish(false, what_ + " failed: the state of the driver cannot be read or changed");
        } else if (*state == StackState::kActive) {
          transition(Transition::kDeactivate, then);
        } else {
          stack_stopped_ = true;
          then();
        }
      }));
}

void Controller::start_stack(Then then)
{
  links_.get_state(
    answer<std::optional<StackState>>(
      [this, then](std::optional<StackState> state) {
        if (!state || *state == StackState::kOther) {
          finish(false, what_ + " failed: the state of the driver cannot be read or changed");
        } else if (*state == StackState::kUnconfigured) {
          transition(
            Transition::kConfigure, [this, then]() {transition(Transition::kActivate, then);});
        } else if (*state == StackState::kInactive) {
          transition(Transition::kActivate, then);
        } else {
          stack_stopped_ = false;
          then();
        }
      }));
}

void Controller::transition(Transition step, Then then)
{
  links_.change_state(
    step,
    answer<bool>(
      [this, step, then](bool success) {
        const char * name = step == Transition::kConfigure ? "configure" :
        step == Transition::kActivate ? "activate" : "deactivate";
        if (!success) {
          finish(false, what_ + " failed: the driver did not " + name);
          return;
        }
        if (step != Transition::kConfigure) {
          stack_stopped_ = step == Transition::kDeactivate;
        }
        then();
      }));
}

void Controller::gate(const std::vector<std::string> & boards, bool enable, Then then)
{
  links_.set_boards(
    boards, enable,
    answer<bool, const std::string &>(
      [this, boards, enable, then](bool success, const std::string & message) {
        if (!success) {
          finish(false, what_ + " failed: " + message);
          return;
        }
        keep(boards, enable);
        then();
      }));
}

void Controller::keep(const std::vector<std::string> & boards, bool enable)
{
  for (const auto & name : boards) {
    choices_[name] = enable;
    if (enable) {
      held_.erase(name);
    } else {
      held_.insert(name);
    }
  }
}

void Controller::pause(Then then)
{
  resume_at_ = now_ + options_.restart_pause;
  resume_ = std::move(then);
}

void Controller::finish(bool success, const std::string & message)
{
  deadline_.reset();
  resume_at_.reset();
  ++call_;
  const Done done = std::move(done_);
  done_ = nullptr;
  next_apply_ = now_ + options_.reapply_period;
  done(success, message);
}

void Controller::report_gate(const std::set<std::string> & stopped)
{
  held_ = stopped;
  gate_reported_ = true;
}

void Controller::report_stack(bool stopped) {stack_stopped_ = stopped;}

void Controller::driver_gone()
{
  gate_reported_ = false;
  stack_stopped_ = false;  // a driver that died is not a stopped one
}

bool Controller::is_stopped(const std::string & board) const
{
  return stack_stopped_ || held_.count(board) != 0;
}

void Controller::tick(double now)
{
  now_ = now;
  if (done_ && deadline_ && now >= *deadline_) {
    links_.give_up();
    finish(false, what_ + " failed: no answer from the driver");
  }
  if (done_ && resume_at_ && now >= *resume_at_) {
    resume_at_.reset();
    const Then then = std::move(resume_);
    then();
  }
  if (!done_ && gate_reported_ && now >= next_apply_) {
    reapply();
  }
}

void Controller::reapply()
{
  // one direction at a time, holding back first
  for (const bool enable : {false, true}) {
    std::vector<std::string> differ;
    for (const auto & [name, wanted] : choices_) {
      if (wanted == enable && (held_.count(name) != 0) == enable) {
        differ.push_back(name);
      }
    }
    if (differ.empty()) {
      continue;
    }
    next_apply_ = now_ + options_.reapply_period;
    links_.set_boards(
      differ, enable, [this, differ, enable](bool success, const std::string &) {
        // a command given since then has the last word
        const bool current = std::all_of(
          differ.begin(), differ.end(),
          [this, enable](const std::string & name) {return choices_[name] == enable;});
        if (success && current) {
          keep(differ, enable);
          note_(std::string(enable ? "start " : "stop ") + join_names(differ) + " applied again");
        }
      });
    return;
  }
}

}  // namespace rover_can
