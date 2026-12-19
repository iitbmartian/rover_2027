#include "rover_aekf_paper/measurements.hpp"

#include "rover_localization_base/angles.hpp"

namespace rover_aekf_paper
{

std::optional<std::pair<Eigen::VectorXd, Eigen::VectorXd>> pick(
  const Source & source, const Values & values)
{
  Eigen::VectorXd z(source.size()), variance(source.size());
  for (int i = 0; i < source.size(); ++i) {
    const auto found = values.find(state_names()[source.states[i]]);
    if (found == values.end()) {
      return std::nullopt;
    }
    z(i) = found->second.first;
    variance(i) = found->second.second;
  }
  return std::make_pair(z, variance);
}

Values wheel_values(const std::array<double, 3> & linear, const std::array<double, 36> & c)
{
  return {{"vx", {linear[0], c[0]}}, {"vy", {linear[1], c[7]}}, {"vz", {linear[2], c[14]}}};
}

Values body_values(double angular_z, const std::array<double, 36> & c)
{
  return {{"vyaw", {angular_z, c[35]}}};
}

Values odometry_values(
  double linear_x, double linear_y, double angular_z, const std::array<double, 36> & c)
{
  return {{"vx", {linear_x, c[0]}}, {"vy", {linear_y, c[7]}}, {"vyaw", {angular_z, c[35]}}};
}

Values imu_values(
  const std::array<double, 4> & q, const std::array<double, 9> & orientation_covariance,
  const std::array<double, 3> & rates, const std::array<double, 9> & rc)
{
  Values out = {
    {"vroll", {rates[0], rc[0]}}, {"vpitch", {rates[1], rc[4]}}, {"vyaw", {rates[2], rc[8]}}};
  if (orientation_covariance[0] != kNoOrientation) {
    const auto rpy = rover_localization_base::rpy_from_quaternion(q[0], q[1], q[2], q[3]);
    out["roll"] = {rpy.roll, orientation_covariance[0]};
    out["pitch"] = {rpy.pitch, orientation_covariance[4]};
  }
  return out;
}

Values gps_values(const std::array<double, 3> & p, const std::array<double, 36> & c)
{
  return {{"x", {p[0], c[0]}}, {"y", {p[1], c[7]}}};
}

}  // namespace rover_aekf_paper
