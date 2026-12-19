// The adaptive EKF: model, core, measurements, the Sage-Husa laws and the estimator, against values
// worked out by hand.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "rover_aekf/estimator.hpp"
#include "rover_aekf/measurements.hpp"
#include "rover_aekf/model.hpp"
#include "rover_aekf/sage_husa.hpp"
#include "rover_localization_base/angles.hpp"

using namespace rover_aekf;  // NOLINT

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
const Source kVx{"vx", {6}};
const Source kYaw{"yaw", {5}};

Vec state(std::initializer_list<std::pair<int, double>> values)
{
  Vec x = Vec::Zero();
  for (const auto & [i, v] : values) {
    x(i) = v;
  }
  return x;
}

EkfCore core(double gate = 1.0)
{
  return EkfCore(std::vector<double>(N, 0.01), false, gate);
}

Eigen::VectorXd one(double v) {return Eigen::VectorXd::Constant(1, v);}
Eigen::MatrixXd one_by_one(double v) {return Eigen::MatrixXd::Constant(1, 1, v);}

bool positive_definite(const Eigen::MatrixXd & m)
{
  return m.allFinite() &&
         Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(0.5 * (m + m.transpose()))
         .eigenvalues()(0) > 0.0;
}

// what a law sees of one correction
UpdateInfo info(
  double innovation = 0.2, double prior = 0.01, double posterior = 0.02,
  double gain = 0.5)
{
  Mat p = Mat::Zero(), post = Mat::Zero();
  p(6, 6) = prior;
  post(6, 6) = posterior;
  Eigen::MatrixXd k = Eigen::MatrixXd::Zero(N, 1);
  k(6, 0) = gain;
  static const Source source = kVx;
  return {&source, one(innovation), one(0.1), Eigen::MatrixXd::Identity(1, 1), k, p, post, 0.0,
    false};
}

const Adaptation kLoose = [] {
    Adaptation a;
    a.warmup_updates = 0;
    a.max_change_ratio = 100.0;
    a.r_ratio_bound = 1000.0;
    a.q_ratio_bound = 1000.0;
    return a;
  }();
}  // namespace

// ---- model -------------------------------------------------------------------------------------

TEST(Model, ForwardSpeedMovesAlongTheHeading)
{
  const Vec out = propagate(state({{6, 2.0}, {5, kPi / 2}}), 0.5);
  EXPECT_NEAR(out(0), 0.0, 1e-12);
  EXPECT_NEAR(out(1), 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(out(6), 2.0);
}

TEST(Model, ARateTurnsTheHeadingAndAPitchRateThePitch)
{
  const Vec out = propagate(state({{11, 0.4}, {10, 0.2}}), 0.5);
  EXPECT_NEAR(out(5), 0.2, 1e-12);
  EXPECT_NEAR(out(4), 0.1, 1e-12);
}

TEST(Model, TheRotationIsARotation)
{
  const Eigen::Matrix3d r = rotation(0.3, -0.2, 0.9);
  EXPECT_NEAR((r * r.transpose() - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);
  EXPECT_NEAR(r.determinant(), 1.0, 1e-12);
}

TEST(Model, TheJacobianMatchesTheClosedFormAndPredictsASmallChange)
{
  const Vec x = state({{6, 1.5}, {7, -0.5}, {5, 0.7}});
  const Mat f = jacobian(x, 0.1);
  EXPECT_NEAR(f(0, 5), (-1.5 * std::sin(0.7) + 0.5 * std::cos(0.7)) * 0.1, 1e-8);
  EXPECT_NEAR(f(0, 6), std::cos(0.7) * 0.1, 1e-8);
  EXPECT_NEAR(f(5, 11), 0.1, 1e-8);
  Vec delta;
  for (int i = 0; i < N; ++i) {
    delta(i) = 1e-4 * (i + 1);
  }
  const Vec x2 = state({{6, 1.0}, {7, 0.2}, {5, 0.5}, {3, 0.1}, {4, -0.2}, {11, 0.3}, {9, 0.1}});
  EXPECT_NEAR(
    (propagate(x2 + delta, 0.2) - propagate(x2, 0.2) - jacobian(x2, 0.2) * delta).norm(), 0.0,
    1e-6);
}

TEST(Model, APitchOf90DegreesStaysFinite)
{
  EXPECT_TRUE(propagate(state({{4, kPi / 2}, {11, 1.0}, {9, 1.0}}), 0.1).allFinite());
}

// ---- core --------------------------------------------------------------------------------------

TEST(Core, AScalarUpdateIsTheKalmanGain)
{
  EkfCore c = core();
  const auto u = c.update(kVx, one(1.0), one_by_one(0.03));
  EXPECT_NEAR(c.x(6), 0.25, 1e-12);  // K = P / (P + R) = 0.01 / 0.04
  EXPECT_NEAR(c.P(6, 6), 0.01 * 0.03 / 0.04, 1e-12);
  EXPECT_NEAR((*u.gain)(6, 0), 0.25, 1e-12);
  EXPECT_NEAR(u.innovation(0), 1.0, 1e-12);
  EXPECT_NEAR((*u.residual)(0), 0.75, 1e-12);
  EXPECT_NEAR(u.mahalanobis, 1.0 / 0.04, 1e-9);
  EXPECT_FALSE(u.gated);
}

TEST(Core, APredictionAddsTheProcessNoiseAndMovesTheState)
{
  EkfCore c = core();
  c.x(6) = 1.0;
  c.predict(0.5, Vec::Constant(0.001));
  EXPECT_NEAR(c.x(0), 0.5, 1e-12);
  EXPECT_NEAR(c.P(6, 6), 0.011, 1e-12);
  EXPECT_NEAR((c.P - c.P.transpose()).norm(), 0.0, 1e-15);
  EXPECT_NEAR(c.previous_posterior(0, 0), 0.01, 1e-15);
}

TEST(Core, TheCovarianceStaysSymmetricAndPositiveOverManySteps)
{
  std::mt19937 rng(3);
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> angle(-3, 3);
  EkfCore c = core();
  for (int i = 0; i < 500; ++i) {
    c.predict(0.02, Vec::Constant(0.01));
    c.update(kVx, one(normal(rng)), one_by_one(0.05));
    c.update(kYaw, one(angle(rng)), one_by_one(0.05));
  }
  EXPECT_NEAR((c.P - c.P.transpose()).norm(), 0.0, 1e-12);
  EXPECT_TRUE(positive_definite(c.P));
}

TEST(Core, AnAngleInnovationTakesTheShortWay)
{
  EkfCore c = core();
  c.x(5) = 3.0;
  const auto u = c.update(kYaw, one(-3.0), one_by_one(0.01));
  EXPECT_NEAR(u.innovation(0), 2 * kPi - 6.0, 1e-12);
  EXPECT_GE(c.x(5), -kPi);
  EXPECT_LT(c.x(5), kPi);
}

TEST(Core, AnOutlierIsRefusedAndTheStateKept)
{
  EkfCore c = core(0.99);
  const Vec x = c.x;
  const Mat p = c.P;
  const auto u = c.update(kVx, one(100.0), one_by_one(0.01));
  EXPECT_TRUE(u.gated);
  EXPECT_FALSE(u.gain.has_value());
  EXPECT_EQ(c.x, x);
  EXPECT_EQ(c.P, p);
  EXPECT_FALSE(c.update(kVx, one(0.1), one_by_one(0.01)).gated);
}

TEST(Core, TheThresholdIsTheChiSquareOfTheSize)
{
  EXPECT_NEAR(core(0.95).threshold(1), 3.841, 1e-3);
  EXPECT_NEAR(core(0.95).threshold(3), 7.815, 1e-3);
  EXPECT_TRUE(std::isinf(core().threshold(1)));
}

TEST(Core, AMeasurementThatIsNotFiniteOrCannotBeInvertedIsRefused)
{
  EkfCore c = core();
  EXPECT_TRUE(c.update(kVx, one(kNan), one_by_one(0.01)).gated);
  EXPECT_TRUE(c.x.allFinite());
  EkfCore zero(std::vector<double>(N, 0.0), false);
  EXPECT_TRUE(zero.update(kVx, one(1.0), one_by_one(0.0)).gated);
  EXPECT_EQ(zero.skipped, 1);
  EkfCore thin(std::vector<double>(N, 1e-30), false);
  const Source both{"vxy", {6, 7}};
  Eigen::MatrixXd r = Eigen::MatrixXd::Zero(2, 2);
  r(0, 0) = 1e-2;
  r(1, 1) = 1e-30;
  Eigen::VectorXd z(2);
  z << 1.0, 1.0;
  EXPECT_TRUE(thin.update(both, z, r).gated);
  EXPECT_EQ(thin.skipped, 1);
}

TEST(Core, TwoDModeHoldsTheFlatStatesAtZero)
{
  EkfCore c(std::vector<double>(N, 0.01), true);
  for (int i : kPlanar) {
    c.x(i) = 1.0;
  }
  c.predict(0.1, Vec::Constant(0.1));
  c.update(Source{"vz", {8}}, one(0.5), one_by_one(0.01));
  for (int i : kPlanar) {
    EXPECT_EQ(c.x(i), 0.0);
    EXPECT_EQ(c.P.row(i).norm(), 0.0);
  }
  EXPECT_GT(c.P(0, 0), 0.0);
}

TEST(Core, ACovarianceGrownBeyondUseStartsAgainAndAStateThatIsNotFiniteIsReplaced)
{
  EkfCore c(std::vector<double>(N, 0.01), false, 1.0, 1.0);
  for (int i = 0; i < 100; ++i) {
    c.predict(1.0, Vec::Constant(1.0));
  }
  EXPECT_GE(c.resets, 1);
  EXPECT_LE(c.P.trace(), 1.0 + N);
  EkfCore d = core();
  d.x(0) = kNan;
  d.predict(0.1, Vec::Constant(0.01));
  EXPECT_TRUE(d.x.allFinite());
  EXPECT_THROW(EkfCore(std::vector<double>(11, 0.01)), std::invalid_argument);
}

// ---- measurements ------------------------------------------------------------------------------

TEST(Measurements, WhatAMessageGivesASource)
{
  std::array<double, 36> c;
  for (int i = 0; i < 36; ++i) {
    c[i] = i;
  }
  const auto wheel = wheel_values({1, 2, 3}, c);
  EXPECT_EQ(wheel.at("vy"), std::make_pair(2.0, 7.0));
  EXPECT_EQ(body_values(0.4, c).at("vyaw"), std::make_pair(0.4, 35.0));
  const auto odometry = odometry_values(0.1, -0.2, 0.4, c);  // wheel_input: wheel_odometry
  EXPECT_EQ(odometry.at("vx"), std::make_pair(0.1, 0.0));
  EXPECT_EQ(odometry.at("vy"), std::make_pair(-0.2, 7.0));
  EXPECT_EQ(odometry.at("vyaw"), std::make_pair(0.4, 35.0));
  EXPECT_EQ(gps_values({5, 6, 7}, c).at("y"), std::make_pair(6.0, 7.0));
  const auto q = rover_localization_base::quaternion_from_rpy(0.1, -0.2, 0.7);
  const auto imu = imu_values(
    q, {0.1, 0, 0, 0, 0.2, 0, 0, 0, 0.3}, {1, 2, 3}, {0.5, 0, 0, 0, 0.6, 0, 0, 0, 0.7});
  EXPECT_NEAR(imu.at("roll").first, 0.1, 1e-12);
  EXPECT_NEAR(imu.at("pitch").first, -0.2, 1e-12);
  EXPECT_EQ(imu.at("vyaw"), std::make_pair(3.0, 0.7));
  EXPECT_EQ(imu.count("yaw"), 0u);
  const auto flat = imu_values({0, 0, 0, 1}, {-1, 0, 0, 0, 0, 0, 0, 0, 0}, {1, 2, 3},
      {0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1});
  EXPECT_EQ(flat.size(), 3u);
}

TEST(Measurements, PickGivesTheStatesInTheOrderOfTheSourceOrNothing)
{
  const Source imu{"imu", {4, 3}};  // pitch, roll
  const auto got = pick(imu, {{"roll", {1.0, 0.1}}, {"pitch", {2.0, 0.2}}, {"yaw", {9, 9}}});
  ASSERT_TRUE(got.has_value());
  EXPECT_EQ(got->first(0), 2.0);
  EXPECT_EQ(got->second(1), 0.1);
  EXPECT_FALSE(pick(imu, {{"roll", {1.0, 0.1}}}).has_value());
}

// ---- Sage-Husa ---------------------------------------------------------------------------------

TEST(SageHusa, TheWeightOfTheNewestEvidence)
{
  EXPECT_NEAR(weight(0.9, 0), 1.0, 1e-12);
  EXPECT_NEAR(weight(0.9, 1), 0.1 / (1 - 0.81), 1e-12);
  EXPECT_NEAR(weight(0.98, 10000), 0.02, 1e-9);
  for (double bad : {0.0, 1.0, 1.5, -0.1}) {
    Adaptation a;
    a.forgetting = bad;
    EXPECT_THROW(SageHusa{a}, std::invalid_argument);
  }
}

TEST(SageHusa, RIsTheInnovationCovarianceLessThePredictionCovariance)
{
  SageHusa law(kLoose);
  const Eigen::MatrixXd r = one_by_one(0.01);
  EXPECT_NEAR(law.adapt_r(info(), r, r)(0, 0), 0.03, 1e-12);  // e^2 - H P- H^T = 0.04 - 0.01
  Adaptation a;
  a.forgetting = 0.9;
  a.warmup_updates = 0;
  a.max_change_ratio = 100.0;
  SageHusa second(a);
  const auto first = second.adapt_r(info(), r, r);
  const double d = 0.1 / (1 - 0.81);
  EXPECT_NEAR(second.adapt_r(info(), first, r)(0, 0), (1 - d) * first(0, 0) + d * 0.03, 1e-12);
}

TEST(SageHusa, QIsTheGainEvidencePlusWhatThePosteriorGained)
{
  SageHusa law(kLoose);
  const Vec q = Vec::Constant(0.001);
  Mat previous = Mat::Zero();
  previous(6, 6) = 0.015;
  const Vec out = law.adapt_q(info(), Mat::Identity(), previous, q, 0.02, q);
  EXPECT_NEAR(out(6), 0.015, 1e-12);  // (0.5 * 0.2)^2 + 0.02 - 0.015
  EXPECT_NEAR(out(0), 0.001 / 100.0, 1e-12);  // nothing seen, down by the largest step
}

TEST(SageHusa, TheSafeguards)
{
  const Eigen::MatrixXd r = one_by_one(0.01);
  Adaptation floor;
  floor.warmup_updates = 0;
  floor.max_change_ratio = 1e9;
  floor.r_floor = 1e-4;
  EXPECT_NEAR(SageHusa(floor).adapt_r(info(0.01, 0.05), r, r)(0, 0), 1e-4, 1e-15);  // negative raw

  Adaptation ratio;
  ratio.warmup_updates = 0;
  ratio.max_change_ratio = 1.5;
  EXPECT_NEAR(SageHusa(ratio).adapt_r(info(3.0), r, r)(0, 0), 0.015, 1e-12);
  EXPECT_NEAR(SageHusa(ratio).adapt_r(info(0.0), r, r)(0, 0), 0.01 / 1.5, 1e-12);

  Adaptation bound;
  bound.warmup_updates = 0;
  bound.max_change_ratio = 1e9;
  bound.r_ratio_bound = 10.0;
  EXPECT_NEAR(SageHusa(bound).adapt_r(info(30.0), r, r)(0, 0), 0.1, 1e-12);

  Adaptation warm;
  warm.warmup_updates = 3;
  warm.max_change_ratio = 100.0;
  SageHusa waiting(warm);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(waiting.adapt_r(info(), r, r)(0, 0), 0.01);
  }
  EXPECT_NE(waiting.adapt_r(info(), r, r)(0, 0), 0.01);

  Adaptation off;
  off.adapt_r = off.adapt_q = false;
  off.warmup_updates = 0;
  EXPECT_EQ(SageHusa(off).adapt_r(info(), r, r)(0, 0), 0.01);
  EXPECT_EQ(SageHusa(kLoose).adapt_r(info(kNan), r, r)(0, 0), 0.01);  // not finite
}

TEST(SageHusa, QIsFrozenWithoutASensibleStepAndAHeldStateKeepsZero)
{
  const Vec q = Vec::Constant(0.001);
  for (double dt : {0.0, -1.0, 2.0}) {
    SageHusa law(kLoose);
    EXPECT_EQ(law.adapt_q(info(), Mat::Identity(), Mat::Zero(), q, dt, q), q);
  }
  Vec held = q;
  held(2) = held(3) = 0.0;
  SageHusa law(kLoose);
  const Vec out = law.adapt_q(info(), Mat::Identity(), Mat::Zero(), held, 0.02, held);
  EXPECT_EQ(out(2), 0.0);
  EXPECT_EQ(out(3), 0.0);
  EXPECT_GT(out(6), 0.0);
}

TEST(SageHusa, AFullMatrixIsKeptPositiveDefinite)
{
  Eigen::MatrixXd previous = Eigen::MatrixXd::Identity(2, 2) * 0.01, wild(2, 2);
  wild << 0.02, 0.5, 0.5, 0.02;  // indefinite
  const Eigen::VectorXd low = Eigen::VectorXd::Constant(2, 1e-4),
    high = Eigen::VectorXd::Constant(2, 1.0);
  const auto out = condition(wild, previous, low, high, 100.0, false);
  EXPECT_TRUE(positive_definite(out));
}

// ---- estimator ---------------------------------------------------------------------------------

namespace
{
  const SourceSpec kWheel{{"vx", "vy", "vz"}, 0.01};
  const SourceSpec kBody{{"vyaw"}, 0.01};

  std::shared_ptr<AdaptationLaw> off()
  {
    Adaptation a;
    a.adapt_r = a.adapt_q = false;
    return std::make_shared<SageHusa>(a);
  }

  Estimator estimator(
    std::shared_ptr<AdaptationLaw> law = off(), bool planar = true,
    double gate = 1.0)
  {
    return Estimator(
    build_sources(kWheel, kBody, SourceSpec{{"roll", "pitch"}, 0.1}, std::nullopt), law,
    std::vector<double>(N, 0.01), std::vector<double>(N, 0.01), planar, gate);
  }
}  // namespace

TEST(Estimator, TheSourcesAreFourWheelsTheBodyYawAndWhatIsSwitchedOn)
{
  EXPECT_EQ(build_sources(kWheel, kBody, std::nullopt, std::nullopt).size(), 5u);
  const auto imu = build_sources(
    kWheel, kBody, SourceSpec{{"roll", "pitch", "vroll", "vyaw"}, 0.1},
    SourceSpec{{"x", "y"}, 1.0});
  ASSERT_EQ(imu.size(), 8u);
  EXPECT_EQ(imu[5].name, "imu_orientation");
  EXPECT_EQ(imu[5].states, (std::vector<int>{3, 4}));
  EXPECT_EQ(imu[6].states, (std::vector<int>{9, 11}));
  EXPECT_EQ(imu[7].name, "gps");
  EXPECT_THROW(named_states({"yawn"}, "imu"), std::invalid_argument);
}

TEST(Estimator, AVelocityMovesThePoseAndAskingAheadDoesNotMoveTheEstimate)
{
  Estimator e = estimator(off(), true);
  for (int k = 1; k <= 200; ++k) {
    for (const char * w : {"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"}) {
      Eigen::VectorXd z(3), v = Eigen::VectorXd::Constant(3, 0.01);
      z << 1.0, 0.0, 0.0;
      e.process(w, z, v, 0.02 * k);
    }
  }
  const auto [x, p] = e.state_at(4.0);
  const auto [ahead, p2] = e.state_at(5.0);
  EXPECT_NEAR(x(6), 1.0, 0.05);
  EXPECT_NEAR(ahead(0), x(0) + 1.0, 0.1);
  EXPECT_NEAR(e.state_at(4.0).first(0), x(0), 1e-12);
}

TEST(Estimator, TimeOrderAndBadValues)
{
  Estimator e = estimator();
  EXPECT_TRUE(e.process("body_yaw", one(0.1), one(0.01), 2.0));
  EXPECT_FALSE(e.process("body_yaw", one(0.1), one(0.01), 1.9));
  EXPECT_TRUE(e.process("body_yaw", one(0.1), one(0.01), 2.0));
  EXPECT_FALSE(e.process("body_yaw", one(kNan), one(0.01), 3.0));
  EXPECT_FALSE(e.process("body_yaw", one(0.1), one(0.01), kNan));
  bool counted = false;
  for (const auto & [key, value] : e.report()) {
    if (key == "out_of_order") {
      counted = value == "1";
    }
  }
  EXPECT_TRUE(counted);
}

TEST(Estimator, AnOutlierIsGatedAndCountedPerSensor)
{
  Estimator e = estimator(off(), true, 0.999);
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
  EXPECT_EQ(report["wheel_fl.updates"], "0");
}

TEST(Estimator, AProcessNoiseThatIsNotUsableIsRefused)
{
  const auto sources = build_sources(kWheel, kBody, std::nullopt, std::nullopt);
  for (auto q : {std::vector<double>(11, 0.1), std::vector<double>(12, -1.0),
      std::vector<double>(12, kNan)})
  {
    EXPECT_THROW(
      Estimator(sources, off(), q, std::vector<double>(N, 0.01)), std::invalid_argument);
  }
}

TEST(Estimator, ANoiseTenTimesTooSmallIsFoundAgain)
{
  std::mt19937 rng(11);
  std::normal_distribution<double> noise(0.0, 0.2);
  Adaptation a;
  a.warmup_updates = 10;
  a.max_change_ratio = 1.2;
  a.adapt_q = false;
  Estimator e(
    {Source{"vx", {6}}}, std::make_shared<SageHusa>(a), std::vector<double>(N, 0.001),
    std::vector<double>(N, 0.01), false);
  double t = 0.0;
  for (int i = 0; i < 4000; ++i) {
    t += 0.02;
    e.process("vx", one(1.0 + noise(rng)), one(0.0004), t);
  }
  std::map<std::string, std::string> report;
  for (const auto & kv : e.report()) {
    report.insert(kv);
  }
  const double r = std::stod(report["vx.r"].substr(1));
  EXPECT_NEAR(r, 0.04, 0.012);
  EXPECT_NEAR(e.state_at(t).first(6), 1.0, 0.1);
}

TEST(Estimator, RAndQStayPositiveOver10000HostileSteps)
{
  std::mt19937 rng(5);
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> wide(-9, 9);
  Adaptation a;
  a.warmup_updates = 5;
  Estimator e(
    {Source{"vx", {6}}, Source{"yaw", {5}}}, std::make_shared<SageHusa>(a),
    std::vector<double>(N, 0.05), std::vector<double>(N, 0.01), false);
  double t = 0.0;
  for (int k = 0; k < 10000; ++k) {
    t += 0.02;
    e.process("vx", one(normal(rng) * (k % 97 == 0 ? 50 : 1.0)), one(0.01), t);
    e.process("yaw", one(wide(rng)), one(0.01), t);
    if (k % 500 == 0) {
      e.process("vx", one(kNan), one(0.01), t);
    }
  }
  for (const auto & [key, value] : e.report()) {
    EXPECT_EQ(value.find("nan"), std::string::npos) << key;
  }
  const auto [x, p] = e.state_at(t);
  EXPECT_TRUE(x.allFinite());
  EXPECT_TRUE(positive_definite(p + 1e-12 * Mat::Identity()));
}
