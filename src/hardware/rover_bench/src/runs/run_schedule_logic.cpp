#include "rover_bench/runs/run_schedule.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace rover_bench
{

RunSchedule::RunSchedule(const std::vector<BoardForm> & forms, int zero_frames)
{
  set_zero_frames(zero_frames);
  for (const auto & form : forms) {
    forms_.emplace(form.board(), form);
  }
}

std::string RunSchedule::start(
  const std::string & board, const Values & values, double seconds, double now)
{
  const BoardForm * found = form(board);
  if (found == nullptr) {
    return "no board " + board + ": the boards are " + board_names();
  }
  const std::string why = refusal(*found, values, seconds);
  if (!why.empty()) {
    return why;
  }
  Values full;
  for (const auto & box : found->boxes()) {
    const auto given = values.find(box.name);
    if (given != values.end()) {
      full[box.name] = given->second;
    } else if (!box.position()) {
      full[box.name] = 0.0;
    }
  }
  zeros_.erase(board);
  runs_[board] = Run{full, now + seconds};
  return "";
}

std::string RunSchedule::refusal(
  const BoardForm & form, const Values & values, double seconds)
{
  const std::string why = value_refusal(form, values);
  return why.empty() ? time_refusal(form, values, seconds) : why;
}

std::string RunSchedule::value_refusal(const BoardForm & form, const Values & values)
{
  for (const auto & value : values) {
    const Box * box = form.box(value.first);
    if (box == nullptr) {
      return form.board() + " has no " + value.first + ": it has " + form.box_names();
    }
    const std::string why = box->problem(value.second);
    if (!why.empty()) {
      return why;
    }
  }
  for (const auto & box : form.boxes()) {
    if (box.position() && values.count(box.name) == 0) {
      return box.name + " is not given: the board moves it with every command";
    }
  }
  return "";
}

std::string RunSchedule::time_refusal(
  const BoardForm & form, const Values & values, double seconds)
{
  if (!std::isfinite(seconds)) {
    return "the time is not a number";
  }
  bool moves = false;
  for (const auto & value : values) {
    moves = moves || form.box(value.first)->position() || value.second != 0.0;
  }
  if (!moves) {
    return "every value is 0: nothing to run";
  }
  if (seconds <= 0.0) {
    return "the time must be above 0 s";
  }
  return "";
}

Values RunSchedule::given(const std::string & board, const Values & values) const
{
  const BoardForm * found = form(board);
  Values kept;
  for (const auto & value : values) {
    if (found == nullptr || found->box(value.first) != nullptr || value.second != 0.0) {
      kept.insert(value);
    }
  }
  return kept;
}

void RunSchedule::stop(const std::string & board)
{
  if (runs_.erase(board) > 0 || zeros_.count(board) > 0) {
    zeros_[board] = zero_frames_;
  }
}

void RunSchedule::stop_all()
{
  std::vector<std::string> boards;
  for (const auto & run : runs_) {
    boards.push_back(run.first);
  }
  for (const auto & board : boards) {
    stop(board);
  }
}

void RunSchedule::set_zero_frames(int zero_frames)
{
  if (zero_frames < 1) {
    throw std::invalid_argument("zero_frames must be at least 1");
  }
  zero_frames_ = zero_frames;
}

bool RunSchedule::running(const std::string & board) const
{
  return runs_.count(board) > 0;
}

bool RunSchedule::quiet(const std::string & board) const
{
  return !running(board) && zeros_.count(board) == 0;
}

double RunSchedule::remaining(const std::string & board, double now) const
{
  const auto run = runs_.find(board);
  return run == runs_.end() ? 0.0 : std::max(0.0, run->second.ends_at - now);
}

std::map<std::string, Values> RunSchedule::tick(double now)
{
  std::vector<std::string> ended;
  for (const auto & run : runs_) {
    if (now >= run.second.ends_at) {
      ended.push_back(run.first);
    }
  }
  for (const auto & board : ended) {
    stop(board);
  }
  std::map<std::string, Values> out;
  for (const auto & run : runs_) {
    out[run.first] = run.second.values;
  }
  for (auto zeros = zeros_.begin(); zeros != zeros_.end(); ) {
    Values & sent = out[zeros->first];
    for (const auto & box : forms_.at(zeros->first).boxes()) {
      if (!box.position()) {
        sent[box.name] = 0.0;
      }
    }
    zeros = --zeros->second <= 0 ? zeros_.erase(zeros) : std::next(zeros);
  }
  return out;
}

const BoardForm * RunSchedule::form(const std::string & board) const
{
  const auto found = forms_.find(board);
  return found == forms_.end() ? nullptr : &found->second;
}

std::string RunSchedule::board_names() const
{
  std::string names;
  for (const auto & form : forms_) {
    names += (names.empty() ? "" : ", ") + form.first;
  }
  return names;
}

}  // namespace rover_bench
