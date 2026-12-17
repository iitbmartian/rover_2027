// Start, stop and restart against a driver that is only a list of calls.
#include <gtest/gtest.h>

#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "rover_can_bus/can_manager/control/board_names.hpp"
#include "rover_can_bus/can_manager/control/controller.hpp"

namespace
{

using rover_can_bus::ControlOptions;
using rover_can_bus::Controller;
using rover_can_bus::StackState;
using rover_can_bus::Transition;

class FakeDriver : public rover_can_bus::DriverLinks
{
public:
  std::vector<std::string> calls;
  std::optional<StackState> state = StackState::kActive;
  bool answers = true;
  bool agrees = true;
  int given_up = 0;
  std::function<void()> held;  // the answer kept back while answers is false

  void get_state(std::function<void(std::optional<StackState>)> done) override
  {
    calls.push_back("state");
    reply([this, done]() {done(state);});
  }

  void change_state(Transition t, std::function<void(bool)> done) override
  {
    calls.push_back(
      t == Transition::kConfigure ? "configure" :
      t == Transition::kActivate ? "activate" : "deactivate");
    reply(
      [this, t, done]() {
        if (agrees) {
          state = t == Transition::kActivate ? StackState::kActive : StackState::kInactive;
        }
        done(agrees);
      });
  }

  void set_boards(
    const std::vector<std::string> & boards, bool enable,
    std::function<void(bool, const std::string &)> done) override
  {
    calls.push_back((enable ? "enable " : "disable ") + rover_can_bus::join_names(boards));
    reply([this, done]() {done(agrees, agrees ? "" : "no gate");});
  }

  void give_up() override {++given_up;}

private:
  void reply(std::function<void()> answer)
  {
    if (answers) {
      answer();
    } else {
      held = answer;
    }
  }
};

class Control : public ::testing::Test
{
protected:
  FakeDriver driver;
  std::vector<std::string> notes;
  Controller controller{ControlOptions{3.0, 0.5, 1.0}, {"fr", "fl", "br"}, driver,
    [this](const std::string & text) {notes.push_back(text);}};
  std::vector<std::pair<bool, std::string>> results;

  void command(const std::string & action, std::vector<std::string> boards, double now = 0.0)
  {
    controller.command(
      action, boards, now,
      [this](bool success, const std::string & text) {results.push_back({success, text});});
  }

  bool succeeded() const {return results.size() == 1 && results[0].first;}

  using Calls = std::vector<std::string>;
};

TEST_F(Control, StopsAndStartsTheWholeStack)
{
  command("stop", {});
  EXPECT_TRUE(succeeded());
  EXPECT_EQ(driver.calls, (Calls{"state", "deactivate"}));
  EXPECT_TRUE(controller.is_stopped("fr"));
  driver.calls.clear();
  results.clear();
  command("start", {});
  EXPECT_TRUE(succeeded());
  EXPECT_EQ(driver.calls, (Calls{"state", "activate"}));
  EXPECT_FALSE(controller.is_stopped("fr"));
}

TEST_F(Control, ConfiguresFirstWhenNeededAndDoesNothingTwice)
{
  driver.state = StackState::kUnconfigured;
  command("start", {});
  EXPECT_EQ(driver.calls, (Calls{"state", "configure", "activate"}));
  driver.calls.clear();
  results.clear();
  command("start", {});
  EXPECT_TRUE(succeeded());
  EXPECT_EQ(driver.calls, (Calls{"state"}));
}

TEST_F(Control, RestartWaitsBetweenStopAndStart)
{
  command("restart", {});
  EXPECT_EQ(driver.calls, (Calls{"state", "deactivate"}));
  EXPECT_TRUE(controller.busy());
  controller.tick(0.4);
  EXPECT_EQ(driver.calls.size(), 2u);
  controller.tick(0.6);
  EXPECT_EQ(driver.calls, (Calls{"state", "deactivate", "state", "activate"}));
  EXPECT_TRUE(succeeded());
}

TEST_F(Control, BoardsGoThroughTheGate)
{
  command("restart", {"fr"});
  EXPECT_TRUE(controller.is_stopped("fr"));
  EXPECT_FALSE(controller.is_stopped("fl"));
  controller.tick(1.0);
  EXPECT_EQ(driver.calls, (Calls{"disable fr", "enable fr"}));
  EXPECT_FALSE(controller.is_stopped("fr"));
  EXPECT_TRUE(succeeded());
}

TEST_F(Control, RefusesWhatItCannotDo)
{
  command("explode", {});
  command("stop", {"nowheel"});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_FALSE(results[0].first);
  EXPECT_NE(results[1].second.find("no such board: nowheel"), std::string::npos);
  EXPECT_TRUE(driver.calls.empty());
}

TEST_F(Control, OneCommandAtATimeAndAnAnswerWithoutTheDriver)
{
  driver.answers = false;
  command("stop", {"fr"});
  command("stop", {"fl"});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_NE(results[0].second.find("busy"), std::string::npos);
  controller.tick(2.9);
  EXPECT_EQ(results.size(), 1u);
  controller.tick(3.1);
  ASSERT_EQ(results.size(), 2u);
  EXPECT_FALSE(results[1].first);
  EXPECT_EQ(driver.given_up, 1);
  driver.held();  // far too late
  EXPECT_EQ(results.size(), 2u);
  EXPECT_FALSE(controller.is_stopped("fr"));
  EXPECT_TRUE(controller.choices().empty());
}

TEST_F(Control, ARefusalIsNotRemembered)
{
  driver.agrees = false;
  command("stop", {"fr"});
  ASSERT_EQ(results.size(), 1u);
  EXPECT_FALSE(results[0].first);
  EXPECT_NE(results[0].second.find("no gate"), std::string::npos);
  EXPECT_TRUE(controller.choices().empty());
  results.clear();
  command("stop", {});
  EXPECT_FALSE(results[0].first);
}

TEST_F(Control, TheChoiceIsAppliedAgainAfterARestartOfTheDriver)
{
  command("stop", {"fr", "fl"});
  driver.calls.clear();
  controller.report_gate({"fr", "fl"});
  controller.tick(2.0);
  EXPECT_TRUE(driver.calls.empty());
  controller.driver_gone();
  controller.tick(4.0);
  EXPECT_TRUE(driver.calls.empty());  // nothing to tell
  EXPECT_TRUE(controller.is_stopped("fr"));
  controller.report_gate({});  // back, and it has forgotten
  controller.tick(5.0);
  EXPECT_EQ(driver.calls, (Calls{"disable fl,fr"}));
  EXPECT_TRUE(controller.is_stopped("fl"));
  EXPECT_EQ(notes.size(), 1u);
}

TEST_F(Control, ABoardStartedByCommandStaysStarted)
{
  controller.report_gate({"br"});  // left off at launch
  controller.tick(0.0);
  EXPECT_TRUE(driver.calls.empty());
  command("start", {"br"});
  controller.report_gate({"br"});  // the driver restarted with it left off again
  controller.tick(2.0);
  EXPECT_EQ(driver.calls, (Calls{"enable br", "enable br"}));
}

TEST_F(Control, FailedAttemptsAreSpaced)
{
  command("stop", {"fr"});
  driver.calls.clear();
  driver.agrees = false;
  controller.report_gate({});
  for (double t = 1.0; t < 3.05; t += 0.1) {
    controller.tick(t);
  }
  EXPECT_LE(driver.calls.size(), 3u);
  EXPECT_GE(driver.calls.size(), 2u);
  EXPECT_TRUE(notes.empty());
}

TEST_F(Control, ADriverThatDiedIsNotAStoppedOne)
{
  controller.report_stack(true);
  EXPECT_TRUE(controller.is_stopped("fr"));
  controller.driver_gone();
  EXPECT_FALSE(controller.is_stopped("fr"));
}

TEST(Names, SplitAndJoin)
{
  EXPECT_EQ(rover_can_bus::split_names("fr, fl,br"), (std::set<std::string>{"br", "fl", "fr"}));
  EXPECT_TRUE(rover_can_bus::split_names("").empty());
  EXPECT_EQ(rover_can_bus::join_names({"a", "b"}), "a,b");
}

}  // namespace
