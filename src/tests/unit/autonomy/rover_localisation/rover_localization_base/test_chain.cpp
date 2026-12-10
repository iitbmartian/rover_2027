// The wheel chain, the covariances and the GPS origin against values worked out by hand.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_localization_base/angles.hpp"
#include "rover_localization_base/body_fit.hpp"
#include "rover_localization_base/chi_square.hpp"
#include "rover_localization_base/geometry.hpp"
#include "rover_localization_base/gps_covariance.hpp"
#include "rover_localization_base/gps_origin.hpp"
#include "rover_localization_base/imu_covariance.hpp"
#include "rover_localization_base/wheel_split.hpp"
#include "rover_localization_base/wheel_velocity.hpp"

using namespace rover_localization_base;  // NOLINT

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
const std::vector<std::string> kJoints = {
  "fl_drive", "fl_steer", "fr_drive", "fr_steer", "bl_drive", "bl_steer", "br_drive", "br_steer"};
}  // namespace

TEST(Geometry, WheelsAreTheFourStationsOfTheFile)
{
  const auto wheels = load_wheels(default_geometry_path());
  EXPECT_DOUBLE_EQ(wheels.radius, 0.14985);
  EXPECT_DOUBLE_EQ(wheels.stations[0].x, 0.372365);
  EXPECT_DOUBLE_EQ(wheels.stations[1].y, -0.218);
  EXPECT_DOUBLE_EQ(wheels.stations[3].x, -0.371204);
  EXPECT_EQ(wheels.stations[3].drive_joint, "br_drive");
  EXPECT_THROW(load_wheels("/no/such/file.yaml"), std::runtime_error);
}

TEST(Angles, WrapAndQuaternionRoundTrip)
{
  EXPECT_NEAR(wrap(3 * kPi / 2), -kPi / 2, 1e-12);
  EXPECT_NEAR(wrap(-3 * kPi / 2), kPi / 2, 1e-12);
  EXPECT_NEAR(wrap(2 * kPi), 0.0, 1e-12);
  for (const auto & rpy : {Rpy{0, 0, 0}, Rpy{0.3, -0.4, 2.0}, Rpy{-1.0, 0.5, -3.0}}) {
    const auto q = quaternion_from_rpy(rpy.roll, rpy.pitch, rpy.yaw);
    const auto back = rpy_from_quaternion(q[0], q[1], q[2], q[3]);
    EXPECT_NEAR(back.roll, rpy.roll, 1e-12);
    EXPECT_NEAR(back.pitch, rpy.pitch, 1e-12);
    EXPECT_NEAR(back.yaw, rpy.yaw, 1e-12);
  }
}

TEST(ChiSquare, QuantilesAgainstTheTables)
{
  EXPECT_NEAR(chi_square_quantile(0.95, 1), 3.841, 1e-3);
  EXPECT_NEAR(chi_square_quantile(0.95, 3), 7.815, 1e-3);
  EXPECT_NEAR(chi_square_quantile(0.99, 2), 9.210, 1e-3);
  EXPECT_NEAR(chi_square_quantile(0.9999, 1), 15.137, 1e-3);
  EXPECT_TRUE(std::isinf(chi_square_quantile(1.0, 2)));
  EXPECT_THROW(chi_square_quantile(0.5, 0), std::invalid_argument);
}

TEST(Splitter, EachWheelIsSentAndAFasterStreamIsThinned)
{
  const auto wheels = load_wheels(default_geometry_path());
  EncoderSplitter splitter(wheels.stations, 0.01);
  const std::vector<double> pos = {1, 2, 3, 4, 5, 6, 7, 8}, vel = {10, 20, 30, 40, 50, 60, 70, 80};
  const auto out = splitter.step(kJoints, pos, vel, 100.0);
  ASSERT_EQ(out.size(), 4u);
  EXPECT_EQ(out[3].wheel, 3u);
  EXPECT_DOUBLE_EQ(out[3].drive_position, 7.0);
  EXPECT_DOUBLE_EQ(out[3].steer_velocity, 80.0);
  EXPECT_TRUE(splitter.step(kJoints, pos, vel, 100.005).empty());  // too soon
  EXPECT_EQ(splitter.step(kJoints, pos, vel, 100.02).size(), 4u);
  EXPECT_EQ(splitter.step(kJoints, pos, vel, 0.5).size(), 4u);  // the clock went back
}

TEST(Splitter, ASpeedThatIsNotFiniteAndAMissingJointAreSkippedAndNamed)
{
  const auto wheels = load_wheels(default_geometry_path());
  EncoderSplitter splitter(wheels.stations, 0.01);
  std::vector<double> pos(8, 1.0), vel(8, 1.0);
  vel[0] = kNan;  // the drive speed of fl
  EXPECT_EQ(splitter.step(kJoints, pos, vel, 1.0).size(), 3u);
  const auto out = splitter.step({"fl_drive", "fl_steer"}, {1.0, 2.0}, {3.0, 4.0}, 2.0);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_TRUE(splitter.missing().count("fr_drive"));
}

TEST(Splitter, WithoutVelocitiesTheyAreDifferenced)
{
  const auto wheels = load_wheels(default_geometry_path());
  EncoderSplitter splitter(wheels.stations, 0.01);
  std::vector<double> pos(8, 0.0);
  splitter.step(kJoints, pos, {}, 1.0);
  pos[0] = 0.5;
  const auto out = splitter.step(kJoints, pos, {}, 1.5);
  EXPECT_NEAR(out[0].drive_velocity, 1.0, 1e-12);
}

TEST(WheelVelocity, TheSpeedIsProjectedAlongTheSteeringAngle)
{
  WheelVelocity model(1);
  const auto s = model.step(2.0, kPi / 2, 0.14985, 0.0, 0.0, 0.0);
  EXPECT_NEAR(s.vx, 0.0, 1e-12);
  EXPECT_NEAR(s.vy, 2.0 * 0.14985, 1e-12);
  EXPECT_NEAR(s.var_x, 0.01, 1e-12);
  EXPECT_NEAR(s.cov_xy, 0.0, 1e-12);
}

TEST(WheelVelocity, NoiseAddsToTheVarianceAlongAndAcrossTheWheel)
{
  WheelVelocity model(1, 0.0);  // no floor
  // with the angle 0 the speed noise is along x (its variance, 0.3^2) and the steering noise
  // across it: speed^2 * 0.2^2, where the speed is the reading plus its own noise
  const auto s = model.step(0.0, 0.0, 0.1, 0.0, 3.0, 0.0);
  EXPECT_NEAR(s.var_x, 0.3 * 0.3, 1e-12);
  EXPECT_NEAR(s.var_y, 0.0, 1e-12);
  const auto t = model.step(0.0, kPi / 2, 0.1, 0.0, 3.0, 0.0);
  EXPECT_NEAR(t.var_y, 0.3 * 0.3, 1e-12);
  EXPECT_NEAR(t.var_x, 0.0, 1e-9);
}

TEST(WheelVelocity, NoiseModeReplacesTheReadingAndBadRequestsAreRefused)
{
  WheelVelocity model(1);
  EXPECT_FALSE(model.set_noise_mode(true, kNan, 0.1).empty());
  EXPECT_FALSE(model.set_noise_mode(true, 0.0, -0.5).empty());
  EXPECT_TRUE(model.set_noise_mode(true, 0.5, 0.0).empty());
  EXPECT_NEAR(model.step(2.0, 0.0, 0.14985, 0.0, 0.0, 0.0).vx, 0.5, 1e-12);
  EXPECT_TRUE(model.set_noise_mode(true, 9.0, 0.0).empty());
  EXPECT_NEAR(model.step(2.0, 0.0, 0.14985, 0.0, 0.0, 0.0).vx, 2.0, 1e-12);  // limited
  EXPECT_TRUE(model.set_noise_mode(false, 0.0, 0.0).empty());
  EXPECT_NEAR(model.step(2.0, 0.0, 0.14985, 0.0, 0.0, 0.0).vx, 2.0 * 0.14985, 1e-12);
}

TEST(WheelVelocity, TheCovarianceOfAWheel)
{
  const auto c = twist_covariance(0.1, 0.2, 0.05);
  EXPECT_EQ(c[0], 0.1);
  EXPECT_EQ(c[7], 0.2);
  EXPECT_EQ(c[1], 0.05);
  EXPECT_EQ(c[6], 0.05);
  EXPECT_EQ(c[14], kVzVariance);
  EXPECT_EQ(c[35], 1e3);
}

namespace
{
Sample sample(double vx, double vy, double stamp, double received, double var = 0.01)
{
  return {vx, vy, var, var, stamp, received};
}
}  // namespace

TEST(BodyFit, ARigidTranslationAndATurnAreFoundFromTheFourWheels)
{
  const auto wheels = load_wheels(default_geometry_path());
  BodyFit fit(wheels.stations);
  const double vx = 0.4, vy = -0.1, w = 0.3;
  for (size_t i = 0; i < 4; ++i) {
    const auto & s = wheels.stations[i];
    fit.add(i, sample(vx - w * s.y, vy + w * s.x, 1.0, 1.0));
  }
  const auto body = fit.step(1.0);
  ASSERT_TRUE(body.has_value());
  EXPECT_NEAR(body->vx, vx, 1e-9);
  EXPECT_NEAR(body->vy, vy, 1e-9);
  EXPECT_NEAR(body->wz, w, 1e-9);
  EXPECT_FALSE(fit.step(1.0).has_value());  // nothing new
}

TEST(BodyFit, LostWheelsStaleStampsAndNonFiniteValuesGiveNothing)
{
  const auto wheels = load_wheels(default_geometry_path());
  BodyFit fit(wheels.stations, 0.1);
  EXPECT_EQ(fit.silent(0.0).size(), 4u);
  for (size_t i = 0; i < 4; ++i) {
    fit.add(i, sample(0.5, 0.0, 1.0, 1.0));
  }
  EXPECT_TRUE(fit.silent(1.05).empty());
  EXPECT_EQ(fit.silent(1.5).size(), 4u);
  fit.add(2, sample(0.5, 0.0, 0.5, 1.0));  // a stamp far from the others
  EXPECT_FALSE(fit.step(1.0).has_value());
  fit.add(2, sample(kNan, 0.0, 1.0, 1.0));
  EXPECT_FALSE(fit.step(1.0).has_value());
}

TEST(Covariances, ImuAndGps)
{
  const auto none = diagonal(-1.0, 0.0, 0.0);
  EXPECT_EQ(orientation_covariance({-1.0, 0, 0, 0, 0, 0, 0, 0, 0}, diagonal(0.1, 0.1, 0.05))[0], -1.0);
  EXPECT_EQ(orientation_covariance({7, 7, 7, 7, 7, 7, 7, 7, 7}, diagonal(0.1, 0.1, 0.05))[8], 0.05);
  (void)none;
  const auto [given, kind] = position_covariance({}, kCovarianceUnknown, 0.25, 1.0);
  EXPECT_EQ(kind, kCovarianceDiagonalKnown);
  EXPECT_EQ(given[0], 0.25);
  EXPECT_EQ(given[8], 1.0);
  const std::array<double, 9> own = {4, 0, 0, 0, 5, 0, 0, 0, 6};
  EXPECT_EQ(position_covariance(own, kCovarianceDiagonalKnown, 0.25, 1.0).first, own);
}

TEST(GpsOrigin, TheMeanOfTheFirstUsableFixes)
{
  OriginAverage origin(3);
  EXPECT_FALSE(origin.add(10.0, 3.0, 100.0));
  EXPECT_FALSE(origin.add(kNan, 3.0, 100.0));  // does not count
  EXPECT_FALSE(origin.add(50.0, 50.0, 0.0, false));  // neither does one without a fix
  EXPECT_FALSE(origin.add(10.2, 3.2, 101.0));
  const auto mean = origin.add(10.1, 3.1, 102.0);
  ASSERT_TRUE(mean.has_value());
  EXPECT_NEAR((*mean)[0], 10.1, 1e-12);
  EXPECT_NEAR((*mean)[1], 3.1, 1e-12);
  EXPECT_NEAR((*mean)[2], 101.0, 1e-12);
  EXPECT_TRUE(origin.done());
  EXPECT_FALSE(origin.add(0.0, 0.0, 0.0));
}

TEST(GpsOrigin, AcrossTheDateLineAndWithoutAveraging)
{
  OriginAverage origin(2);
  origin.add(0.0, 179.9, 0.0);
  const auto mean = origin.add(0.0, -179.9, 0.0);
  EXPECT_NEAR(std::fabs((*mean)[1]), 180.0, 1e-9);
  EXPECT_TRUE(OriginAverage(1).done());
  EXPECT_THROW(OriginAverage(0), std::invalid_argument);
}
