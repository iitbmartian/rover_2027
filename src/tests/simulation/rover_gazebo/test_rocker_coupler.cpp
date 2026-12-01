// Hand checked cases of the suspension coupling law.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "rover_gazebo/rocker_coupler.hpp"

using rover_gazebo::Constraint;
using rover_gazebo::Gains;
using rover_gazebo::RockerCoupler;
using rover_gazebo::Values;

namespace
{
const Gains kStiff{8000.0, 0.0, 400.0, 1.0e6, 0.0};
constexpr double kDt = 0.001;
}  // namespace

TEST(RockerCoupler, PushesBothJointsOfAConstraint)
{
  // joint 1 = -0.5 x joint 0. Joint 1 is 0.01 rad too high.
  RockerCoupler coupler({Constraint{1, 0, -0.5}});
  coupler.set_rest_to_zero();
  const Values pos{0.0, 0.01, 0.0, 0.0};
  const Values torque = coupler.step(pos, Values{}, kDt, kStiff);
  // gain = 8000 * 0.01 = 80: joint 1 gets -80 and joint 0 gets +80 * (-0.5) = -40
  EXPECT_NEAR(torque[1], -80.0, 1e-9);
  EXPECT_NEAR(torque[0], -40.0, 1e-9);
  EXPECT_EQ(torque[2], 0.0);
  EXPECT_EQ(torque[3], 0.0);
}

TEST(RockerCoupler, HoldsTheCapturedRestPoseWithNoPush)
{
  RockerCoupler coupler({Constraint{1, 0, -0.5}});
  const Values settled{0.02, -0.003, 0.0, 0.0};
  coupler.capture(settled);
  const Values torque = coupler.step(settled, Values{}, kDt, kStiff);
  for (double t : torque) {
    EXPECT_NEAR(t, 0.0, 1e-12);
  }
}

TEST(RockerCoupler, LimitsTheTorque)
{
  RockerCoupler coupler({Constraint{1, 0, -0.5}});
  coupler.set_rest_to_zero();
  const Values torque = coupler.step(Values{0.0, 1.0, 0.0, 0.0}, Values{}, kDt, kStiff);
  EXPECT_DOUBLE_EQ(torque[1], -400.0);
}

TEST(RockerCoupler, LimitsHowFastTheTorqueChanges)
{
  RockerCoupler coupler({Constraint{1, 0, -0.5}});
  coupler.set_rest_to_zero();
  const Gains slow{8000.0, 0.0, 400.0, 10000.0, 0.0};  // 10 N m per 1 ms step
  const Values torque = coupler.step(Values{0.0, 0.01, 0.0, 0.0}, Values{}, kDt, slow);
  EXPECT_NEAR(torque[1], -10.0, 1e-9);
}

TEST(RockerCoupler, DampsTheRateOfTheResidual)
{
  RockerCoupler coupler({Constraint{1, 0, -0.5}});
  coupler.set_rest_to_zero();
  const Gains damped{0.0, 50.0, 400.0, 1.0e6, 0.0};
  // residual rate = 0.2 - (-0.5 x 0) = 0.2 for joint 1
  const Values torque = coupler.step(Values{}, Values{0.0, 0.2, 0.0, 0.0}, kDt, damped);
  EXPECT_NEAR(torque[1], -10.0, 1e-9);
}

TEST(RockerCoupler, FiltersAJointInTwoConstraintsOnlyOnce)
{
  RockerCoupler coupler({Constraint{1, 0, -0.5}, Constraint{2, 1, 1.0}});
  coupler.set_rest_to_zero();
  const Gains filtered{0.0, 100.0, 1000.0, 1.0e6, 0.01};
  const Values vel{0.0, 1.0, 0.0, 0.0};
  coupler.step(vel, vel, kDt, filtered);  // starts the filter at the reading
  const Values torque = coupler.step(Values{}, Values{0.0, 0.0, 0.0, 0.0}, kDt, filtered);
  // alpha = 0.001 / 0.011: the joint's rate falls from 1 to 1 - alpha, not twice that
  const double rate = 1.0 - 0.001 / 0.011;
  EXPECT_NEAR(torque[2], 100.0 * rate, 1e-6);
}

TEST(RockerCoupler, RefusesAValueThatIsNegativeOrNotFinite)
{
  using Limits = std::numeric_limits<double>;
  for (double bad : {-1.0, Limits::quiet_NaN(), Limits::infinity(), -Limits::infinity()}) {
    const std::string why = rover_gazebo::value_problem("damping", bad);
    EXPECT_NE(why.find("damping"), std::string::npos) << bad;
  }
  EXPECT_EQ(rover_gazebo::value_problem("damping", 0.0), "");
  EXPECT_EQ(rover_gazebo::value_problem("damping", 50.0), "");
}
