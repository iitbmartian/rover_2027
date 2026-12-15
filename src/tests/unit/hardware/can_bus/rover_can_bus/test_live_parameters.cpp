// LiveParameters: a live value applies at once, a refused value changes nothing, and several
// changes of restart values within restart_delay ask for one restart.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/parameters/live_parameters.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace
{

using rover_can_bus::LiveParameters;
using rover_can_bus::ParameterChecks;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;

constexpr double kDelay = 0.2;  // s

class LiveParametersTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("live_parameters_test");
    node_->declare_parameter<double>("speed", 1.0);
    node_->declare_parameter<int64_t>("depth", 5);
    node_->declare_parameter<int64_t>("stray", 1);  // declared, but not in the table
    node_->declare_parameter<int64_t>("extra", 1);  // declared, but not in the table yet
    const std::vector<ParameterEntry> entries = {
      {"speed", ParameterKind::kLive, ParameterChecks::above_zero("speed")},
      {"depth", ParameterKind::kRestart, ParameterChecks::whole_number("depth", 1, 100)}};
    live_ = std::make_unique<LiveParameters>(
      node_->get_node_parameters_interface(), node_->get_node_base_interface(),
      node_->get_node_timers_interface(), entries, kDelay,
      [this](const std::string & name, const rclcpp::ParameterValue & value) {
        applied_.emplace_back(name, value.get<double>());
      },
      [this]() {++restarts_;});
  }

  // Runs the node's timers for this long.
  void spin_for(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  rcl_interfaces::msg::SetParametersResult set(const std::string & name, double value)
  {
    return node_->set_parameter(rclcpp::Parameter(name, value));
  }

  rcl_interfaces::msg::SetParametersResult set(const std::string & name, int64_t value)
  {
    return node_->set_parameter(rclcpp::Parameter(name, value));
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<LiveParameters> live_;
  std::vector<std::pair<std::string, double>> applied_;
  int restarts_ = 0;
};

TEST_F(LiveParametersTest, ALiveValueAppliesAtOnceAndAsksForNoRestart)
{
  EXPECT_TRUE(set("speed", 2.5).successful);
  ASSERT_EQ(applied_.size(), 1u);  // before any spin
  EXPECT_EQ(applied_[0].first, "speed");
  EXPECT_DOUBLE_EQ(applied_[0].second, 2.5);
  EXPECT_DOUBLE_EQ(node_->get_parameter("speed").as_double(), 2.5);
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 0);
  EXPECT_FALSE(live_->restart_pending());
}

TEST_F(LiveParametersTest, NotANumberAndNegativeValuesAreRefused)
{
  const auto nan = set("speed", std::nan(""));
  EXPECT_FALSE(nan.successful);
  EXPECT_NE(nan.reason.find("speed"), std::string::npos) << nan.reason;
  EXPECT_FALSE(set("speed", -1.0).successful);
  EXPECT_FALSE(set("speed", 0.0).successful);
  EXPECT_TRUE(applied_.empty());
  EXPECT_DOUBLE_EQ(node_->get_parameter("speed").as_double(), 1.0);
}

TEST_F(LiveParametersTest, AParameterOutsideTheTableIsRefused)
{
  const auto result = set("stray", int64_t{2});
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("stray"), std::string::npos) << result.reason;
  EXPECT_EQ(node_->get_parameter("stray").as_int(), 1);
}

TEST_F(LiveParametersTest, SeveralRestartChangesWithinTheDelayGiveOneRestart)
{
  EXPECT_TRUE(set("depth", int64_t{6}).successful);
  EXPECT_TRUE(live_->restart_pending());
  spin_for(kDelay / 4);
  EXPECT_TRUE(set("depth", int64_t{7}).successful);
  EXPECT_TRUE(set("depth", int64_t{8}).successful);
  EXPECT_EQ(restarts_, 0);  // not before the delay
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 1);
  EXPECT_FALSE(live_->restart_pending());
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 1);  // the timer fired once
}

TEST_F(LiveParametersTest, ALaterChangeAsksForAnotherRestart)
{
  EXPECT_TRUE(set("depth", int64_t{6}).successful);
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 1);
  EXPECT_TRUE(set("depth", int64_t{9}).successful);
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 2);
}

TEST_F(LiveParametersTest, ARefusedRestartValueAsksForNoRestart)
{
  EXPECT_FALSE(set("depth", int64_t{0}).successful);
  EXPECT_FALSE(set("depth", int64_t{101}).successful);
  EXPECT_FALSE(live_->restart_pending());
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 0);
  EXPECT_EQ(node_->get_parameter("depth").as_int(), 5);
}

TEST_F(LiveParametersTest, TheSameValueAsksForNoRestart)
{
  EXPECT_TRUE(set("depth", int64_t{5}).successful);
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 0);
}

TEST_F(LiveParametersTest, ALiveChangeBesideARestartChangeStillApplies)
{
  EXPECT_TRUE(set("depth", int64_t{6}).successful);
  EXPECT_TRUE(set("speed", 3.0).successful);
  EXPECT_EQ(applied_.size(), 1u);
  spin_for(kDelay * 3);
  EXPECT_EQ(restarts_, 1);
}

TEST_F(LiveParametersTest, ANewTableMakesANewNameSettableAndDropsAnOldOne)
{
  EXPECT_FALSE(set("extra", int64_t{2}).successful);  // not in the table yet
  live_->set_entries(
    {{"extra", ParameterKind::kRestart, ParameterChecks::whole_number("extra", 1, 100)}});
  EXPECT_TRUE(set("extra", int64_t{2}).successful);
  EXPECT_TRUE(live_->restart_pending());
  EXPECT_FALSE(set("speed", 2.0).successful);  // dropped from the table
}

}  // namespace
