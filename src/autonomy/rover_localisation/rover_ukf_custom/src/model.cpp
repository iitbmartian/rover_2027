#include "rover_ukf_custom/model.hpp"

#include <cmath>

namespace rover_ukf_custom
{

const std::array<std::string, N> & state_names()
{
  static const std::array<std::string, N> names = {
    "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "vroll", "vpitch", "vyaw"};
  return names;
}

bool is_angle(int state)
{
  return state >= kAngles.front() && state <= kAngles.back();
}

Eigen::Matrix3d rotation(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  Eigen::Matrix3d r;
  r << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr;
  return r;
}

Eigen::Vector3d euler_rates(double roll, double pitch, const Eigen::Vector3d & rates)
{
  double cos_pitch = std::cos(pitch);
  if (std::fabs(cos_pitch) < kMinCosPitch) {
    cos_pitch = std::copysign(kMinCosPitch, cos_pitch);
  }
  const double tan_pitch = std::sin(pitch) / cos_pitch;
  const double sr = std::sin(roll), cr = std::cos(roll);
  Eigen::Matrix3d e;
  e << 1.0, sr * tan_pitch, cr * tan_pitch,
    0.0, cr, -sr,
    0.0, sr / cos_pitch, cr / cos_pitch;
  return e * rates;
}

Vec propagate(const Vec & x, double dt)
{
  Vec out = x;
  out.segment<3>(0) += rotation(x(3), x(4), x(5)) * x.segment<3>(6) * dt;
  out.segment<3>(3) += euler_rates(x(3), x(4), x.segment<3>(9)) * dt;
  return out;
}

Mat jacobian(const Vec & x, double dt, double step)
{
  Mat f;
  for (int i = 0; i < N; ++i) {
    Vec up = x, down = x;
    up(i) += step;
    down(i) -= step;
    f.col(i) = (propagate(up, dt) - propagate(down, dt)) / (2.0 * step);
  }
  return f;
}

}  // namespace rover_ukf_custom
