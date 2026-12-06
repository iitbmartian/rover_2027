// The motion model of the rover: 12 states, body velocities integrated into a world pose.
//
// State: x y z, roll pitch yaw, vx vy vz (body frame), wroll wpitch wyaw (body rates). The speeds are
// constant over a step, so the filter learns them from the wheels and the IMU. No ROS.
#pragma once

#include <array>
#include <string>

#include <Eigen/Dense>

namespace rover_ukf_custom
{

constexpr int N = 12;
using Vec = Eigen::Matrix<double, N, 1>;
using Mat = Eigen::Matrix<double, N, N>;

const std::array<std::string, N> & state_names();
constexpr std::array<int, 3> kAngles = {3, 4, 5};  // states that wrap at +-pi
// z, roll, pitch, vz, vroll, vpitch: held at zero in two_d_mode
constexpr std::array<int, 6> kPlanar = {2, 3, 4, 8, 9, 10};
constexpr double kMinCosPitch = 1e-3;  // the Euler rates are singular at +-90 degrees of pitch

bool is_angle(int state);

Eigen::Matrix3d rotation(double roll, double pitch, double yaw);  // body to world
Eigen::Vector3d euler_rates(double roll, double pitch, const Eigen::Vector3d & rates);

// The state after dt seconds, angles not wrapped, so that it is smooth for the Jacobian.
Vec propagate(const Vec & x, double dt);
// d propagate / d x, by central differences.
Mat jacobian(const Vec & x, double dt, double step = 1e-6);

}  // namespace rover_ukf_custom
