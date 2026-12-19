// The adaptive EKF of the paper: model, core, measurements, its two laws and the estimator, against
// values worked out by hand.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "rover_aekf_paper/estimator.hpp"
#include "rover_aekf_paper/measurements.hpp"
#include "rover_aekf_paper/model.hpp"
#include "rover_aekf_paper/paper_law.hpp"
#include "rover_localization_base/angles.hpp"

using namespace rover_aekf_paper;  // NOLINT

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
}  // namespace

// ---- the laws of arXiv 1702.00884 ---------------------------------------------------------------

namespace
{
UpdateInfo info(
  double innovation = 0.2, double residual = 0.1, double prior = 0.01,
  double gain = 0.5)
{
  Mat p = Mat::Zero();
  p(6, 6) = prior;
  Eigen::MatrixXd k = Eigen::MatrixXd::Zero(N, 1);
  k(6, 0) = gain;
  static const Source source = kVx;
  return {&source, one(innovation), one(residual), Eigen::MatrixXd::Identity(1, 1), k, p, p, 0.0,
    false};
}

Adaptation no_floor()
{
  Adaptation a;
  a.q_min_ratio = 0.0;
  return a;
}
}  // namespace

TEST(PaperLaw, AlphaMustBeFromZeroToBelowOne)
{
  for (double bad : {1.0, 1.5, -0.1}) {
    Adaptation a;
    a.alpha = bad;
    EXPECT_THROW(PaperLaw{a}, std::invalid_argument);
  }
  Adaptation zero;
  zero.alpha = 0.0;
  EXPECT_NO_THROW(PaperLaw{zero});
}

TEST(PaperLaw, RIsAlphaRPlusTheRestOfTheResidualAndThePrior)
{
  // Eq. 11: 0.3 * 0.04 + 0.7 * (0.1^2 + 0.01) = 0.012 + 0.014
  const auto r = one_by_one(0.04);
  EXPECT_NEAR(PaperLaw().adapt_r(info(), r, r)(0, 0), 0.026, 1e-12);
}

TEST(PaperLaw, QIsAlphaQPlusThePartOfTheInnovationTheGainPassesOn)
{
  // Eq. 15: 0.3 * 0.001 + 0.7 * (0.5 * 0.2)^2 = 0.0003 + 0.007
  Vec q = Vec::Zero();
  q(6) = 0.001;
  const Vec out = PaperLaw(no_floor()).adapt_q(info(), Mat::Identity(), Mat::Zero(), q, 1.0, q);
  EXPECT_NEAR(out(6), 0.0073, 1e-12);
  EXPECT_EQ((out.array() != 0.0).count(), 1);  // a state held at zero stays zero
}

TEST(PaperLaw, NothingIsSubtractedSoRAndQStayPositiveForAnyInput)
{
  PaperLaw law(no_floor());
  std::mt19937 rng(3);
  std::normal_distribution<double> normal(0.0, 3.0);
  std::uniform_real_distribution<double> unit(0, 1);
  Eigen::MatrixXd r = one_by_one(0.04);
  Vec q = Vec::Constant(0.01);
  for (int i = 0; i < 2000; ++i) {
    const auto u = info(normal(rng), normal(rng), std::fabs(normal(rng)) * 0.03, unit(rng));
    r = law.adapt_r(u, r, r);
    q = law.adapt_q(u, Mat::Identity(), Mat::Zero(), q, 0.02, q);
    ASSERT_GT(r(0, 0), 0.0);
    ASSERT_GE(q.minCoeff(), 0.0);
  }
}

TEST(PaperLaw, AQNoMeasurementTouchesDecaysWithoutAFloorAndHoldsWithOne)
{
  const Vec q0 = Vec::Constant(0.01);
  for (auto [ratio, held] : {std::pair{0.0, false}, std::pair{0.1, true}}) {
    Adaptation a;
    a.q_min_ratio = ratio;
    PaperLaw law(a);
    Vec q = q0;
    for (int i = 0; i < 200; ++i) {
      q = law.adapt_q(info(), Mat::Identity(), Mat::Zero(), q, 1.0, q0);
    }
    EXPECT_EQ(q(0) >= 0.001 - 1e-12, held);
    EXPECT_EQ(q(0) < 1e-12, !held);
  }
}

TEST(PaperLaw, NothingChangesForAValueNotFiniteAGapOrASwitchOff)
{
  PaperLaw law;
  const auto r = one_by_one(0.04);
  EXPECT_EQ(law.adapt_r(info(0.2, kNan), r, r)(0, 0), 0.04);
  Vec q = Vec::Constant(0.01);
  EXPECT_EQ(law.adapt_q(info(kNan), Mat::Identity(), Mat::Zero(), q, 0.02, q), q);
  EXPECT_EQ(law.adapt_q(info(), Mat::Identity(), Mat::Zero(), q, 5.0, q), q);
  EXPECT_EQ(law.adapt_q(info(), Mat::Identity(), Mat::Zero(), q, 0.0, q), q);
  UpdateInfo gated = info();
  gated.residual.reset();
  gated.gated = true;
  EXPECT_EQ(law.adapt_r(gated, r, r)(0, 0), 0.04);
  Adaptation off;
  off.adapt_r = off.adapt_q = false;
  EXPECT_EQ(PaperLaw(off).adapt_r(info(), r, r)(0, 0), 0.04);
  EXPECT_EQ(PaperLaw(off).adapt_q(info(), Mat::Identity(), Mat::Zero(), q, 0.02, q), q);
}

TEST(PaperLaw, FullMatricesStayPositiveDefiniteWhenDiagonalOnlyIsOff)
{
  Adaptation a;
  a.diagonal_only = false;
  a.r_min_ratio = 1e-3;
  PaperLaw law(a);
  static const Source two{"v2", {6, 7}};
  Mat p = Mat::Identity() * 0.01;
  Eigen::MatrixXd k = Eigen::MatrixXd::Zero(N, 2);
  k(6, 0) = k(7, 1) = 0.5;
  Eigen::VectorXd innovation(2), residual(2);
  innovation << 0.3, -0.3;
  residual << 0.2, 0.1;
  const UpdateInfo u{&two, innovation, residual, Eigen::MatrixXd::Identity(2, 2), k, p, p, 0.0,
    false};
  Eigen::MatrixXd r = Eigen::MatrixXd::Identity(2, 2) * 0.04;
  for (int i = 0; i < 50; ++i) {
    r = law.adapt_r(u, r, r);
  }
  EXPECT_TRUE(positive_definite(r));
  EXPECT_GT(std::fabs(r(0, 1)), 0.0);
}

TEST(PaperLaw, ASensorThatAlwaysReadsZeroCannotDriveRToZero)
{
  // the residual of such a sensor is 0, without a floor R falls until S is singular
  const auto zero = info(0.0, 0.0, 0.0);
  const auto r0 = one_by_one(0.01);
  auto r = r0;
  for (int i = 0; i < 500; ++i) {
    r = PaperLaw().adapt_r(zero, r, r0);
  }
  EXPECT_NEAR(r(0, 0), 1e-4, 1e-12);
  Adaptation paper;
  paper.r_min_ratio = 0.0;
  r = r0;
  for (int i = 0; i < 500; ++i) {
    r = PaperLaw(paper).adapt_r(zero, r, r0);
  }
  EXPECT_LT(r(0, 0), 1e-100);  // the law as written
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
    return std::make_shared<PaperLaw>(a);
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

TEST(Estimator, ANoiseTenTimesTooSmallRaisesRAndTheEstimateStaysRight)
{
  std::mt19937 rng(11);
  std::normal_distribution<double> noise(0.0, 0.2);
  Estimator e(
    {Source{"vx", {6}}}, std::make_shared<PaperLaw>(), std::vector<double>(N, 0.001),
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
  EXPECT_GT(std::stod(report["vx.r"].substr(1)), 0.0004);
  EXPECT_NEAR(e.state_at(t).first(6), 1.0, 0.1);
  EXPECT_EQ(report["q_rate"].find("nan"), std::string::npos);
}
