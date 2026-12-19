// The histogram filter: where a known peak goes, that mass is kept, what a correction does, the
// velocity fusion and the localizer.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_histogram_filter/estimator.hpp"
#include "rover_histogram_filter/grid.hpp"
#include "rover_histogram_filter/velocity.hpp"

using namespace rover_histogram_filter;  // NOLINT

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

GridSettings sharp()
{
  GridSettings s;
  s.position_noise = 0.0;
  s.yaw_noise = 0.0;
  s.start_position_sigma = 0.01;
  return s;
}

double total(const HistogramFilter & f)
{
  double sum = 0.0;
  for (double v : f.belief()) {
    sum += v;
  }
  return sum;
}
}  // namespace

TEST(Grid, TheBeliefStartsAsAPeakAtTheStartPose)
{
  HistogramFilter f(GridSettings(), 1.0, -2.0, 0.5);
  const auto m = f.mean();
  EXPECT_NEAR(m.x, 1.0, 0.05);
  EXPECT_NEAR(m.y, -2.0, 0.05);
  EXPECT_NEAR(m.yaw, 0.5, 0.05);
  EXPECT_NEAR(total(f), 1.0, 1e-9);
}

TEST(Grid, ASteadyVelocityMovesThePeakThatFar)
{
  HistogramFilter f(sharp());
  for (int i = 0; i < 400; ++i) {
    f.predict(0.5, 0.0, 0.0, 0.05);  // 10 m
  }
  const auto m = f.mean();
  EXPECT_NEAR(m.x, 10.0, 0.1);
  EXPECT_NEAR(m.y, 0.0, 0.1);
  EXPECT_LT(f.mass_lost, 1e-6);  // the window followed
}

TEST(Grid, AMoveSmallerThanACellIsNotLostNorBlurred)
{
  HistogramFilter f(sharp());
  for (int i = 0; i < 1000; ++i) {
    f.predict(0.1, 0.0, 0.0, 0.01);  // 1 mm per step, 100 times below a cell
  }
  EXPECT_NEAR(f.mean().x, 1.0, 0.06);
  EXPECT_LT(std::sqrt(f.covariance()(0, 0)), 0.06);  // no spread from interpolation
}

TEST(Grid, TheVelocityIsInTheBodyFrameAndFollowsTheYaw)
{
  GridSettings s = sharp();
  s.start_yaw_sigma = 0.01;
  HistogramFilter left(s);
  GridSettings flat;
  flat.position_noise = 0.0;
  flat.yaw_noise = 0.0;
  HistogramFilter ahead(flat, 0.0, 0.0, kPi / 2);
  for (int i = 0; i < 100; ++i) {
    left.predict(0.0, 1.0, 0.0, 0.02);  // left of the rover, facing +x
    ahead.predict(1.0, 0.0, 0.0, 0.02);  // ahead, facing +y
  }
  EXPECT_NEAR(left.mean().x, 0.0, 0.1);
  EXPECT_NEAR(left.mean().y, 2.0, 0.1);
  EXPECT_NEAR(ahead.mean().x, 0.0, 0.1);
  EXPECT_NEAR(ahead.mean().y, 2.0, 0.1);
}

TEST(Grid, ATurnChangesTheYawAndWrapsAround)
{
  HistogramFilter f(sharp());
  for (int i = 0; i < 200; ++i) {
    f.predict(0.0, 0.0, 0.5, 0.05);  // 5 rad
  }
  EXPECT_NEAR(wrap_angle(f.mean().yaw - 5.0), 0.0, 0.1);
}

TEST(Grid, WithNoCorrectionTheSpreadOnlyGrowsAndTheMassIsKept)
{
  GridSettings s;
  s.position_noise = 0.1;
  HistogramFilter f(s);
  std::vector<double> spread;
  for (int k = 0; k < 300; ++k) {
    f.predict(0.2, 0.0, 0.0, 0.05, 0.01);
    if (k % 100 == 99) {
      spread.push_back(std::sqrt(f.covariance()(1, 1)));
    }
  }
  EXPECT_LT(spread[0], spread[1]);
  EXPECT_LT(spread[1], spread[2]);
  EXPECT_NEAR(total(f), 1.0, 1e-9);
  EXPECT_EQ(f.corrections, 0);
}

TEST(Grid, APositionFixPullsTheMeanAndNarrowsTheSpread)
{
  GridSettings s;
  s.position_noise = 0.2;
  HistogramFilter f(s);
  for (int i = 0; i < 200; ++i) {
    f.predict(0.0, 0.0, 0.0, 0.05);
  }
  const double before = f.covariance()(0, 0);
  EXPECT_TRUE(f.correct_position(0.4, -0.3, 0.01, 0.01));
  EXPECT_NEAR(f.mean().x, 0.4, 0.1);
  EXPECT_NEAR(f.mean().y, -0.3, 0.1);
  EXPECT_LT(f.covariance()(0, 0), before);
}

TEST(Grid, TheWeightOfAFixGoesWithItsVariance)
{
  GridSettings s;
  s.position_noise = 0.3;
  HistogramFilter loose(s), tight(s);
  for (auto * f : {&loose, &tight}) {
    for (int i = 0; i < 200; ++i) {
      f->predict(0.0, 0.0, 0.0, 0.05);
    }
  }
  loose.correct_position(1.0, 0.0, 4.0, 4.0);
  tight.correct_position(1.0, 0.0, 0.01, 0.01);
  EXPECT_GT(tight.mean().x, loose.mean().x);
  EXPECT_GT(loose.mean().x, 0.0);
}

TEST(Grid, AnAbsoluteYawCorrectsTheYawOnly)
{
  GridSettings s;
  s.yaw_noise = 0.3;
  HistogramFilter f(s);
  for (int i = 0; i < 100; ++i) {
    f.predict(0.0, 0.0, 0.0, 0.05);
  }
  const auto before = f.mean();
  EXPECT_TRUE(f.correct_yaw(0.6, 0.01));
  const auto m = f.mean();
  EXPECT_NEAR(m.yaw, 0.6, 0.1);
  EXPECT_NEAR(m.x, before.x, 1e-6);
  EXPECT_NEAR(m.y, before.y, 1e-6);
}

TEST(Grid, AnOutlierFixDoesNotRemoveTheBeliefAndBadInputIsRefused)
{
  HistogramFilter f;
  EXPECT_TRUE(f.correct_position(50.0, 50.0, 0.01, 0.01));  // a long way outside the window
  EXPECT_NEAR(total(f), 1.0, 1e-9);
  EXPECT_EQ(f.resets, 0);
  const auto before = f.belief();
  EXPECT_FALSE(f.correct_position(kNan, 0.0, 1.0, 1.0));
  EXPECT_FALSE(f.correct_position(0.0, 0.0, 0.0, 1.0));
  EXPECT_FALSE(f.correct_position(0.0, 0.0, 1.0, -1.0));
  EXPECT_FALSE(f.correct_yaw(kNan, 1.0));
  EXPECT_EQ(f.belief(), before);
}

TEST(Grid, ABeliefThatIsNotFiniteStartsAgainAroundTheLastPlace)
{
  HistogramFilter f(GridSettings(), 3.0, 1.0);
  const auto size = f.belief().size();
  // a measurement with a huge variance cannot do it, a velocity that is not finite is refused, so
  // the belief is spoiled through a correction that underflows everything
  f.correct_position(1e6, 1e6, 1e-12, 1e-12);
  f.predict(0.0, 0.0, 0.0, 0.05);
  EXPECT_NEAR(total(f), 1.0, 1e-9);
  EXPECT_EQ(f.belief().size(), size);
  EXPECT_TRUE(f.covariance().allFinite());
}

TEST(Grid, BadStepsAndVelocitiesAreSkippedAndCounted)
{
  HistogramFilter f;
  const auto before = f.belief();
  const double inf = std::numeric_limits<double>::infinity();
  for (auto [dt, v] : {std::pair{0.0, 1.0}, {-1.0, 1.0}, {kNan, 1.0}, {0.05, kNan}, {0.05, inf}}) {
    EXPECT_FALSE(f.predict(v, 0.0, 0.0, dt));
  }
  EXPECT_EQ(f.skipped, 5);
  EXPECT_EQ(f.belief(), before);
}

TEST(Grid, TheWindowFollowsTheRoverFarBeyondItsSize)
{
  GridSettings s = sharp();
  s.half_size = 2.0;
  HistogramFilter f(s);
  for (int i = 0; i < 1000; ++i) {
    f.predict(1.0, 0.0, 0.0, 0.05);  // 50 m through a 4 m window
  }
  EXPECT_NEAR(f.mean().x, 50.0, 0.2);
  EXPECT_NEAR(total(f), 1.0, 1e-9);
  EXPECT_EQ(f.resets, 0);
}

TEST(Grid, TheCovarianceIsSymmetricAndPositive)
{
  GridSettings s;
  s.position_noise = 0.2;
  s.yaw_noise = 0.1;
  HistogramFilter f(s);
  for (int i = 0; i < 100; ++i) {
    f.predict(0.3, 0.1, 0.2, 0.05);
  }
  const Eigen::Matrix3d c = f.covariance();
  EXPECT_NEAR((c - c.transpose()).norm(), 0.0, 1e-12);
  EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(c).eigenvalues()(0), -1e-12);
}

TEST(Grid, AGridThatCannotWorkIsRefused)
{
  GridSettings resolution, window, bins;
  resolution.resolution = 0.0;
  window.half_size = 0.2;
  bins.yaw_bins = 3;
  for (const auto & s : {resolution, window, bins}) {
    EXPECT_THROW(HistogramFilter{s}, std::invalid_argument);
  }
}

// ---- velocity ----------------------------------------------------------------------------------

TEST(Velocity, ValuesAreWeightedByTheInverseOfTheirVariance)
{
  VelocityFusion f(0.5, 0.0);
  f.update("a", 1.0, {{"vx", {1.0, 0.01}}}, 1.0);
  f.update("b", 1.0, {{"vx", {2.0, 0.03}}}, 1.0);
  const Velocity v = f.fused(1.0);
  EXPECT_NEAR(v.vx, (1.0 / 0.01 + 2.0 / 0.03) / (1 / 0.01 + 1 / 0.03), 1e-12);
  EXPECT_EQ(v.sources, 2);
}

TEST(Velocity, ASensorThatHasNotSpokenForTheTimeoutIsLeftOut)
{
  VelocityFusion f(0.5, 1e-4);
  f.update("a", 1.0, {{"vx", {1.0, 0.01}}}, 1.0);
  f.update("b", 2.0, {{"vx", {3.0, 0.01}}}, 1.0);
  EXPECT_NEAR(f.fused(2.2).vx, 3.0, 1e-12);
  EXPECT_EQ(f.fused(2.2).sources, 1);
  const Velocity stale = f.fused(5.0);
  EXPECT_EQ(stale.vx, 0.0);
  EXPECT_EQ(stale.sources, 0);
}

TEST(Velocity, TheVarianceFloorKeepsFourWheelsFromLookingFourTimesSurer)
{
  VelocityFusion f(0.5, 1e-3);
  for (const char * w : {"a", "b", "c", "d"}) {
    f.update(w, 1.0, {{"vx", {1.0, 1e-5}}, {"vy", {0.0, 1e-5}}}, 1.0);
  }
  EXPECT_NEAR(f.fused(1.0).var_xy, 1e-3, 1e-12);
}

TEST(Velocity, ABadValueIsDroppedAndABadVarianceReplaced)
{
  VelocityFusion f;
  EXPECT_FALSE(f.update("a", 1.0, {{"vx", {kNan, 0.1}}}, 0.5));
  EXPECT_FALSE(f.update("a", kNan, {{"vx", {1.0, 0.1}}}, 0.5));
  EXPECT_FALSE(f.update("a", 1.0, {{"speed", {1.0, 0.1}}}, 0.5));
  EXPECT_TRUE(f.update("a", 1.0, {{"vx", {2.0, kNan}}}, 0.5));
  EXPECT_NEAR(f.fused(1.0).var_xy, 0.5 * (0.5 + 0.0) * 1.0 + 0.0 * 0.5, 1e-9);
}

TEST(Velocity, AxesAreFusedSeparately)
{
  VelocityFusion f;
  f.update("wheel", 1.0, {{"vx", {1.0, 0.01}}, {"vy", {0.2, 0.01}}}, 1.0);
  f.update("imu", 1.0, {{"vyaw", {0.4, 0.01}}}, 1.0);
  const Velocity v = f.fused(1.0);
  EXPECT_NEAR(v.vx, 1.0, 1e-12);
  EXPECT_NEAR(v.vy, 0.2, 1e-12);
  EXPECT_NEAR(v.vyaw, 0.4, 1e-12);
}

TEST(Velocity, SmoothingFollowsAStepWithTheTimeConstant)
{
  VelocityFusion f(0.5, 0.0, 0.5);
  f.update("a", 0.0, {{"vx", {0.0, 0.01}}}, 1.0);
  for (int k = 1; k <= 25; ++k) {  // 0.5 s of a step to 1.0 at 50 Hz
    f.update("a", 0.02 * k, {{"vx", {1.0, 0.01}}}, 1.0);
  }
  EXPECT_NEAR(f.fused(0.5).vx, 1.0 - std::exp(-1.0), 0.03);
  VelocityFusion raw(0.5, 0.0, 0.0);
  raw.update("a", 0.0, {{"vx", {0.0, 0.01}}}, 1.0);
  raw.update("a", 0.02, {{"vx", {1.0, 0.01}}}, 1.0);
  EXPECT_EQ(raw.fused(0.02).vx, 1.0);
}

TEST(Velocity, SettingsThatCannotWorkAreRefused)
{
  EXPECT_THROW(VelocityFusion(0.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(VelocityFusion(-1.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(VelocityFusion(1.0, -1.0, 0.0), std::invalid_argument);
  EXPECT_THROW(VelocityFusion(1.0, 0.0, -1.0), std::invalid_argument);
}

// ---- localizer ---------------------------------------------------------------------------------

namespace
{
  Localizer localizer(
    double max_dt = 0.5, bool yaw_absolute = false,
    GridSettings s = GridSettings())
  {
    s.position_noise = s.position_noise == GridSettings().position_noise ? 0.02 : s.position_noise;
    return Localizer(HistogramFilter(s), VelocityFusion(0.5, 1e-4), max_dt, yaw_absolute);
  }

  double drive(Localizer & loc, double seconds, double vx = 0.5, double start = 0.0)
  {
    double t = start;
    for (int i = 0; i < static_cast<int>(seconds * 20); ++i) {
      t += 0.05;
      loc.velocity("wheel", t, {{"vx", {vx, 0.01}}, {"vy", {0.0, 0.01}}, {"vyaw", {0.0, 0.01}}},
        1.0);
      loc.step(t);
    }
    return t;
  }

  std::string value_of(
    const Localizer & loc, const std::string & key,
    std::optional<double> now = std::nullopt)
  {
    for (const auto & [k, v] : loc.report(now)) {
      if (k == key) {
        return v;
      }
    }
    return "";
  }
}  // namespace

TEST(Localizer, TheFirstStepOnlySetsTheTime)
{
  Localizer loc = localizer();
  EXPECT_FALSE(loc.step(10.0));
  EXPECT_NEAR(loc.state().x, 0.0, 0.05);
}

TEST(Localizer, DrivingMovesTheEstimateAndItReportsDeadReckoning)
{
  Localizer loc = localizer();
  const double t = drive(loc, 10.0);
  EXPECT_NEAR(loc.state().x, 5.0, 0.15);
  EXPECT_NEAR(loc.state().vx, 0.5, 1e-6);
  EXPECT_EQ(value_of(loc, "dead_reckoning", t), "True");
  EXPECT_EQ(value_of(loc, "corrections", t), "0");
  EXPECT_EQ(value_of(loc, "seconds_since_correction", t), "None");
  EXPECT_EQ(value_of(loc, "velocity_sources", t), "1");
}

TEST(Localizer, AGpsFixCorrectsTheDriftAndTheReportSaysSo)
{
  Localizer loc = localizer();
  const double t = drive(loc, 10.0, 0.55);  // the wheels read 10 % too high
  const double drifted = loc.state().x;
  EXPECT_GT(drifted, 5.3);
  for (int i = 0; i < 30; ++i) {
    EXPECT_TRUE(loc.gps(t, 5.0, 0.0, 0.04, 0.04, 1.0));
  }
  EXPECT_LT(std::fabs(loc.state().x - 5.0), 0.5 * std::fabs(drifted - 5.0));
  EXPECT_EQ(value_of(loc, "dead_reckoning", t + 1.0), "False");
  EXPECT_NEAR(std::stod(value_of(loc, "seconds_since_correction", t + 1.0)), 1.0, 1e-9);
}

TEST(Localizer, AFixWithoutAVarianceUsesTheDefault)
{
  Localizer loc = localizer();
  drive(loc, 2.0);
  EXPECT_TRUE(loc.gps(2.0, 1.0, 0.0, kNan, 0.0, 1.0));
  EXPECT_FALSE(loc.gps(2.0, kNan, 0.0, 1.0, 1.0, 1.0));
  EXPECT_EQ(value_of(loc, "refused"), "1");
}

TEST(Localizer, ALongGapIsNotIntegratedAndATimeThatGoesBackChangesNothing)
{
  Localizer loc = localizer(0.5);
  const double t = drive(loc, 2.0);
  const double x = loc.state().x;
  loc.velocity("wheel", t + 30.0, {{"vx", {0.5, 0.01}}}, 1.0);
  EXPECT_FALSE(loc.step(t + 30.0));
  EXPECT_NEAR(loc.state().x, x, 1e-6);
  EXPECT_EQ(value_of(loc, "long_gaps"), "1");
  for (double bad : {t + 30.0, t, kNan, std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(loc.step(bad));
  }
}

TEST(Localizer, TheTiltGoesToTheOutputAndTheYawOnlyWhenAsked)
{
  GridSettings wide;
  wide.position_noise = 0.02;
  wide.yaw_noise = 0.3;
  wide.start_yaw_sigma = 0.5;
  Localizer off(HistogramFilter(wide), VelocityFusion(), 0.5, false);
  Localizer on(HistogramFilter(wide), VelocityFusion(), 0.5, true);
  for (auto * loc : {&off, &on}) {
    drive(*loc, 1.0);
    EXPECT_TRUE(loc->attitude(0.1, -0.05, 0.8, 0.01, 1.0));
    EXPECT_EQ(loc->state().roll, 0.1);
    EXPECT_EQ(loc->state().pitch, -0.05);
  }
  EXPECT_LT(std::fabs(off.state().yaw), 0.1);
  EXPECT_NEAR(on.state().yaw, 0.8, 0.2);
  EXPECT_FALSE(off.attitude(kNan, 0.0, 0.0, 0.1, 1.0));
  EXPECT_EQ(value_of(off, "refused"), "1");
}
