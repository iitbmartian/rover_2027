#include "rover_can_boards/board/state_batch.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace rover_can_boards
{

StateBatch::StateBatch(const std::vector<FrameRule> & rx)
{
  std::map<double, std::vector<std::string>> by_period;
  for (const FrameRule & rule : rx) {
    if (rule.period > 0.0) {
      by_period[rule.period].push_back(rule.name);
    }
  }
  for (const auto & [period, names] : by_period) {
    if (names.size() < 2) {
      continue;
    }
    for (const std::string & name : names) {
      groups_[name] = names;
    }
  }
}

StateBatch::Step StateBatch::take(const std::string & frame)
{
  Step step;
  if (done_) {
    held_.clear();
    done_ = false;
  }
  const std::vector<std::string> & group = group_of(frame);
  const bool repeat = std::find(held_.begin(), held_.end(), frame) != held_.end();
  const bool other = !held_.empty() &&
    std::find(group.begin(), group.end(), held_.front()) == group.end();
  if (repeat || other) {
    step.publish_before = true;
    held_.clear();
  }
  held_.push_back(frame);
  if (group.empty() || complete()) {
    step.publish_after = true;
    done_ = true;
  }
  return step;
}

std::string StateBatch::held() const
{
  std::string names;
  for (const std::string & name : held_) {
    names += (names.empty() ? "" : ",") + name;
  }
  return names;
}

const std::vector<std::string> & StateBatch::group_of(const std::string & frame) const
{
  static const std::vector<std::string> kAlone;
  const auto found = groups_.find(frame);
  return found == groups_.end() ? kAlone : found->second;
}

bool StateBatch::complete() const
{
  const std::vector<std::string> & group = group_of(held_.front());
  const auto is_held = [this](const std::string & name) {
      return std::find(held_.begin(), held_.end(), name) != held_.end();
    };
  return std::all_of(group.begin(), group.end(), is_held);
}

}  // namespace rover_can_boards
