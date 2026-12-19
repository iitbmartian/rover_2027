// The own UKF: against the Kalman filter where both are exact, against sampling where they are not,
// and what it does with trouble.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "rover_localization_base/angles.hpp"
#include "rover_ukf_custom/estimator.hpp"
#include "rover_ukf_custom/measurements.hpp"
#include "rover_ukf_custom/model.hpp"
#include "rover_ukf_custom/ukf_core.hpp"

using namespace rover_ukf_custom;  // NOLINT

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
const Source kVx{"vx", {6}};
const Source kYaw{"yaw", {5}};

Eigen::VectorXd one(double v) {return Eigen::VectorXd::Constant(1, v);}
Eigen::MatrixXd one_by_one(double v) {return Eigen::MatrixXd::Constant(1, 1, v);}

UkfCore core(double gate = 1.0, double max_trace = 1e6)
{
  return UkfCore(std::vector<double>(N, 0.01), false, gate, max_trace);
}

Vec state(std::initializer_list<std::pair<int, double>> values)
{
  Vec x = Vec::Zero();
  for (const auto & [i, v] : values) {
    x(i) = v;
  }
  return x;
}
}  // namespace

TEST(Weights, TheWeightsOfTheMeanSumToOne)
{
  for (auto [alpha, kappa] : {std::pair{1.0, 0.0}, {0.5, 0.0}, {0.001, 0.0}, {1.0, 2.0}}) {
    const auto w = weights(6, alpha, 2.0, kappa);
    EXPECT_NEAR(w.spread, alpha * alpha * (6 + kappa), 1e-12);
    EXPECT_NEAR(w.mean.sum(), 1.0, 1e-6);
    EXPECT_EQ(w.mean.size(), 13);
    EXPECT_EQ(w.covariance.size(), 13);
  }
}

TEST(Weights, WithTheDefaultConstantsNoWeightIsNegative)
{
  const auto w = weights(12, 1.0, 2.0, 0.0);
  EXPECT_GE(w.mean.minCoeff(), 0.0);
  EXPECT_GE(w.covariance.minCoeff(), 0.0);
}

TEST(Weights, ConstantsWithoutSigmaPointsAreRefused)
{
  for (auto [alpha, kappa] : {std::pair{0.0, 0.0}, {-1.0, 0.0}, {1.0, -6.0}, {kNan, 0.0}}) {
    EXPECT_THROW(weights(6, alpha, 2.0, kappa), std::invalid_argument);
  }
}

TEST(Prediction, ForALinearModelItIsThatOfTheKalmanFilter)
{
  std::mt19937 rng(1);
  std::normal_distribution<double> normal;
  Eigen::MatrixXd a(4, 4), f(4, 4);
  Eigen::VectorXd x(4);
  for (int i = 0; i < 4; ++i) {
    x(i) = normal(rng);
    for (int j = 0; j < 4; ++j) {
      a(i, j) = normal(rng);
      f(i, j) = normal(rng);
    }
  }
  const Eigen::MatrixXd p = a * a.transpose() + Eigen::MatrixXd::Identity(4, 4);
  for (double alpha : {1.0, 0.3}) {
    const auto w = weights(4, alpha, 2.0, 0.0);
    const auto out = unscented_prediction(
      x, p, [&](const Eigen::MatrixXd & points) {
        return Eigen::MatrixXd(points * f.transpose());
      }, w);
    EXPECT_NEAR((out.mean - f * x).norm(), 0.0, 1e-9);
    EXPECT_NEAR((out.covariance - f * p * f.transpose()).norm(), 0.0, 1e-8);
    EXPECT_FALSE(out.repaired);
  }
}

TEST(Prediction, AnUncertainHeadingShortensTheMeanMotionAsItShould)
{
  // the mean of v cos(yaw) over a normal yaw is v exp(-var / 2), which a linearised filter misses
  UkfCore c = core();
  c.x(6) = 1.0;
  c.P = Mat::Identity() * 1e-12;
  c.P(5, 5) = 0.04;
  c.predict(1.0, Vec::Zero());
  EXPECT_NEAR(c.x(0), std::exp(-0.02), 1e-3);
}

TEST(Core, ACorrectionIsTheKalmanGain)
{
  UkfCore c = core();
  const auto u = c.update(kVx, one(1.0), one_by_one(0.03));
  EXPECT_NEAR(c.x(6), 0.25, 1e-12);
  EXPECT_NEAR(c.P(6, 6), 0.01 * 0.03 / 0.04, 1e-12);
  EXPECT_NEAR(u.mahalanobis, 1.0 / 0.04, 1e-9);
  EXPECT_FALSE(u.gated);
}

TEST(Core, APredictionAddsTheProcessNoiseAndMovesTheState)
{
  UkfCore c = core();
  c.x(6) = 1.0;
  c.P = Mat::Identity() * 1e-9;
  c.predict(0.5, Vec::Constant(0.001));
  EXPECT_NEAR(c.x(0), 0.5, 1e-9);
  EXPECT_NEAR(c.P(6, 6), 0.001, 1e-8);
}

TEST(Core, AHeadingAcrossPiIsPredictedAndCorrectedTheShortWay)
{
  UkfCore c = core();
  c.x(5) = kPi - 0.01;
  c.x(11) = 1.0;
  c.predict(0.02, Vec::Zero());
  EXPECT_NEAR(c.x(5), -kPi + 0.01, 1e-3);
  EXPECT_LT(c.P(5, 5), 0.02);
  const auto u = c.update(kYaw, one(kPi - 0.01), one_by_one(0.01));
  EXPECT_NEAR(u.innovation(0), -0.02, 1e-4);
}

TEST(Core, TwoDModeHoldsTheFlatStatesAndSpreadsNoPointsForThem)
{
  UkfCore c(std::vector<double>(N, 0.01), true);
  c.x(6) = 1.0;
  c.predict(0.1, Vec::Constant(0.01));
  for (int i : kPlanar) {
    EXPECT_EQ(c.x(i), 0.0);
    EXPECT_EQ(c.P.row(i).norm(), 0.0);
  }
  EXPECT_EQ(c.repairs, 0);
}

TEST(Core, ALongRunStaysANumberAndPositiveDefinite)
{
  // the case that turns robot_localization's UKF into NaN: a heading nothing measures
  for (bool planar : {true, false}) {
    for (double yaw_noise : {0.001, 1.0}) {
      std::mt19937 rng(3);
      std::normal_distribution<double> normal;
      UkfCore c(std::vector<double>(N, 1e-9), planar);
      Vec q = Vec::Constant(0.05);
      q(5) = yaw_noise;
      const Source rates{"rates", {9, 10, 11}}, tilt{"tilt", {3, 4}};
      for (int i = 0; i < 3000; ++i) {
        c.predict(0.02, q * 0.02);
        c.update(kVx, one(0.5 + 0.1 * normal(rng)), one_by_one(0.01));
        Eigen::VectorXd r(3), t(2);
        r << 0.05 * normal(rng), 0.05 * normal(rng), 0.05 * normal(rng);
        t << 0.01 * normal(rng), 0.01 * normal(rng);
        c.update(rates, r, Eigen::MatrixXd::Identity(3, 3) * 0.01);
        c.update(tilt, t, Eigen::MatrixXd::Identity(2, 2) * 0.1);
      }
      EXPECT_TRUE(c.x.allFinite());
      EXPECT_TRUE(c.P.allFinite());
      EXPECT_EQ(c.resets, 0) << "planar " << planar << " yaw noise " << yaw_noise;
    }
  }
}

TEST(Core, ACovarianceWithoutASquareRootIsRepairedAndCounted)
{
  Eigen::MatrixXd m(2, 2);
  m << 1.0, 2.0, 2.0, 1.0;
  const auto [root, repaired] = square_root(m);
  EXPECT_TRUE(repaired);
  EXPECT_TRUE(root.allFinite());
  UkfCore c = core();
  c.P(6, 6) = -1.0;
  c.predict(0.02, Vec::Constant(0.001));
  EXPECT_EQ(c.repairs, 1);
  EXPECT_TRUE(c.x.allFinite());
}

TEST(Core, MeasurementsThatCannotBeUsedAreRefused)
{
  UkfCore c = core();
  const Vec before = c.x;
  EXPECT_TRUE(c.update(kVx, one(kNan), one_by_one(0.01)).gated);
  EXPECT_EQ(c.x, before);
  EXPECT_EQ(c.skipped, 1);
  UkfCore gate = core(0.99);
  EXPECT_TRUE(gate.update(kVx, one(100.0), one_by_one(0.01)).gated);
  EXPECT_FALSE(gate.update(kVx, one(0.1), one_by_one(0.01)).gated);
  EXPECT_TRUE(std::isinf(core().threshold(1)));
}

TEST(Core, ACovarianceGrownBeyondUseStartsAgain)
{
  UkfCore c = core(1.0, 1.0);
  c.predict(0.02, Vec::Constant(1.0));
  EXPECT_EQ(c.resets, 1);
  EXPECT_NEAR((c.P - Mat::Identity() * 0.01).norm(), 0.0, 1e-12);
}

TEST(Core, AStartCovarianceThatIsNotUsableIsRefused)
{
  for (auto p0 : {std::vector<double>(11, 0.01), std::vector<double>(12, 0.0),
      std::vector<double>(12, kNan)})
  {
    EXPECT_THROW(UkfCore{p0}, std::invalid_argument);
  }
}

TEST(Model, ForwardSpeedMovesAlongTheHeadingAndThePitchOf90DegreesStaysFinite)
{
  const Vec out = propagate(state({{6, 2.0}, {5, kPi / 2}}), 0.5);
  EXPECT_NEAR(out(1), 1.0, 1e-12);
  EXPECT_TRUE(propagate(state({{4, kPi / 2}, {11, 1.0}, {9, 1.0}}), 0.1).allFinite());
}

TEST(Estimator, TheSourcesAndTheirNames)
{
  const SourceSpec wheel{{"vx", "vy", "vz"}, 0.01}, yaw{{"vyaw"}, 0.01};
  EXPECT_EQ(build_sources(wheel, yaw, std::nullopt, std::nullopt).size(), 5u);
  const auto all = build_sources(wheel, yaw, SourceSpec{{"roll", "pitch", "vroll", "vyaw"}, 0.1},
    SourceSpec{{"x", "y"}, 1.0});
  EXPECT_EQ(all.size(), 8u);
  EXPECT_EQ(all[6].states, (std::vector<int>{9, 11}));
  EXPECT_THROW(named_states({"yawn"}, "imu"), std::invalid_argument);
}

namespace
{
Estimator estimator(double gate = 1.0)
{
  CoreSettings core;
  core.gate_probability = gate;
  return Estimator(
    build_sources(
      SourceSpec{{"vx", "vy", "vz"}, 0.01}, SourceSpec{{"vyaw"}, 0.01},
      SourceSpec{{"roll", "pitch"}, 0.1}, std::nullopt),
    std::vector<double>(N, 0.001), std::vector<double>(N, 0.01), core);
}
}  // namespace

TEST(Estimator, AVelocityMovesThePoseAndAskingAheadDoesNotMoveTheEstimate)
{
  Estimator e = estimator();
  for (int k = 1; k <= 200; ++k) {
    for (const char * w : {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"}) {
      Eigen::VectorXd z(3);
      z << 1.0, 0.0, 0.0;
      e.process(w, z, Eigen::VectorXd::Constant(3, 0.01), 0.02 * k);
    }
  }
  const auto x = e.state_at(4.0).first, ahead = e.state_at(5.0).first;
  EXPECT_NEAR(x(6), 1.0, 0.05);
  EXPECT_NEAR(x(0), 4.0, 0.2);
  EXPECT_NEAR(ahead(0), x(0) + 1.0, 0.1);
  EXPECT_NEAR(e.state_at(4.0).first(0), x(0), 1e-12);
}

TEST(Estimator, EachMessageBringsItsVarianceAndABadOneIsReplaced)
{
  Estimator sure = estimator(), unsure = estimator(), bad = estimator();
  sure.process("body_yaw", one(1.0), one(0.0001), 1.0);
  unsure.process("body_yaw", one(1.0), one(1.0), 1.0);
  bad.process("body_yaw", one(1.0), one(kNan), 1.0);
  EXPECT_GT(sure.state_at(1.0).first(11), 0.9);
  EXPECT_LT(unsure.state_at(1.0).first(11), 0.1);
  EXPECT_NEAR(bad.state_at(1.0).first(11), 0.5, 1e-9);  // the default 0.01 against P0 0.01
}

TEST(Estimator, DataOlderThanTheStateOrNotFiniteIsNotUsed)
{
  Estimator e = estimator();
  EXPECT_FALSE(e.process("body_yaw", one(kNan), one(0.01), 1.0));
  EXPECT_FALSE(e.process("body_yaw", one(0.1), one(0.01), std::numeric_limits<double>::infinity()));
  EXPECT_TRUE(e.process("body_yaw", one(0.1), one(0.01), 2.0));
  EXPECT_FALSE(e.process("body_yaw", one(0.1), one(0.01), 1.9));
}

TEST(Estimator, AnOutlierIsGatedAndCountedPerSensor)
{
  Estimator e = estimator(0.999);
  for (int k = 1; k < 50; ++k) {
    e.process("body_yaw", one(0.1), one(0.01), 0.02 * k);
  }
  EXPECT_FALSE(e.process("body_yaw", one(50.0), one(0.01), 1.5));
  std::map<std::string, std::string> report;
  for (const auto & kv : e.report()) {
    report.insert(kv);
  }
  EXPECT_EQ(report["body_yaw.gated"], "1");
  EXPECT_EQ(report["body_yaw.updates"], "49");
}

TEST(Estimator, AProcessNoiseThatIsNotUsableIsRefused)
{
  const auto sources = build_sources(
    SourceSpec{{"vx"}, 0.01}, SourceSpec{{"vyaw"}, 0.01}, std::nullopt, std::nullopt);
  for (auto q : {std::vector<double>(11, 0.1), std::vector<double>(12, -1.0),
      std::vector<double>(12, kNan)})
  {
    EXPECT_THROW(Estimator(sources, q, std::vector<double>(N, 0.01)), std::invalid_argument);
  }
}

TEST(Measurements, WhatAMessageGivesASource)
{
  std::array<double, 36> c;
  for (int i = 0; i < 36; ++i) {
    c[i] = i;
  }
  EXPECT_EQ(wheel_values({1, 2, 3}, c).at("vz"), std::make_pair(3.0, 14.0));
  EXPECT_EQ(body_values(0.4, c).at("vyaw"), std::make_pair(0.4, 35.0));
  const auto odometry = odometry_values(0.1, -0.2, 0.4, c);  // wheel_input: wheel_odometry
  EXPECT_EQ(odometry.at("vx"), std::make_pair(0.1, 0.0));
  EXPECT_EQ(odometry.at("vy"), std::make_pair(-0.2, 7.0));
  EXPECT_EQ(odometry.at("vyaw"), std::make_pair(0.4, 35.0));
  const auto q = rover_localization_base::quaternion_from_rpy(0.1, -0.2, 0.7);
  const auto imu = imu_values(q, {0.1, 0, 0, 0, 0.2, 0, 0, 0, 0.3}, {1, 2, 3},
      {0.5, 0, 0, 0, 0.6, 0, 0, 0, 0.7});
  EXPECT_NEAR(imu.at("pitch").first, -0.2, 1e-12);
  EXPECT_EQ(imu_values({0, 0, 0, 1}, {-1, 0, 0, 0, 0, 0, 0, 0, 0}, {1, 2, 3},
    {0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1}).size(), 3u);
  const Source s{"imu", {4, 3}};
  const auto got = pick(s, {{"roll", {1.0, 0.1}}, {"pitch", {2.0, 0.2}}});
  ASSERT_TRUE(got.has_value());
  EXPECT_EQ(got->first(0), 2.0);
  EXPECT_FALSE(pick(s, {{"roll", {1.0, 0.1}}}).has_value());
}
