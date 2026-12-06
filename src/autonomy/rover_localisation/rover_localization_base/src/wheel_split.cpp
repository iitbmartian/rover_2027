#include "rover_localization_base/wheel_split.hpp"

#include <cmath>

namespace rover_localization_base
{

EncoderSplitter::EncoderSplitter(const std::array<Station, 4> & stations, double min_dt)
: stations_(stations), min_dt_(min_dt), wheel_last_{}
{
}

std::vector<WheelEncoder> EncoderSplitter::step(
  const std::vector<std::string> & names, const std::vector<double> & positions,
  const std::vector<double> & velocities, double stamp)
{
  std::map<std::string, size_t> index;
  for (size_t i = 0; i < names.size(); ++i) {
    index.emplace(names[i], i);
  }
  std::vector<WheelEncoder> out;
  for (size_t w = 0; w < stations_.size(); ++w) {
    // a time before the last one means the clock jumped back, which starts afresh
    if (has_last_[w]) {
      const double since = stamp - wheel_last_[w];
      if (since >= 0.0 && since < min_dt_) {
        continue;
      }
    }
    Joint drive, steer;
    if (!joint(stations_[w].drive_joint, index, positions, velocities, stamp, drive) ||
      !joint(stations_[w].steer_joint, index, positions, velocities, stamp, steer))
    {
      continue;
    }
    if (!std::isfinite(drive.velocity) || !std::isfinite(steer.position)) {
      continue;  // the speed and the angle are what is used
    }
    out.push_back({w, drive.position, steer.position, drive.velocity, steer.velocity});
    wheel_last_[w] = stamp;
    has_last_[w] = true;
  }
  return out;
}

bool EncoderSplitter::joint(
  const std::string & name, const std::map<std::string, size_t> & index,
  const std::vector<double> & positions, const std::vector<double> & velocities, double stamp,
  Joint & out)
{
  const auto found = index.find(name);
  if (found == index.end()) {
    missing_.insert(name);
    return false;
  }
  const size_t i = found->second;
  if (i >= positions.size()) {
    return false;
  }
  const double position = positions[i];
  double velocity;
  if (i < velocities.size()) {
    velocity = velocities[i];
  } else {
    const auto last = joint_last_.find(name);
    const double before = last == joint_last_.end() ? position : last->second.first;
    const double then = last == joint_last_.end() ? stamp : last->second.second;
    velocity = stamp > then ? (position - before) / (stamp - then) : 0.0;
  }
  joint_last_[name] = {position, stamp};
  out = {position, velocity};
  return true;
}

}  // namespace rover_localization_base
