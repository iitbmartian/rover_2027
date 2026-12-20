// DriverKeeper: the next lifecycle step of one driver: bring it up, bring a fallen one back,
// respect a stop.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace rover_can_bus::supervisor
{

/// A lifecycle transition the keeper asks for.
enum class Step {kConfigure, kActivate};

/// configure or activate.
const char * step_name(Step step);

/// Where the keeper stands with its driver.
enum class Phase
{
  kStarting,  ///< brought up at launch
  kUp,        ///< was active: a fall is recovered
  kStopped,   ///< a stop was commanded, or the driver was found inactive at the start
  kGaveUp,    ///< too many failed steps in a row
};

/// The note of a driver in its starting phase.
constexpr char kBringingUp[] = "bringing up";

/// Settings of every DriverKeeper. See the example of DriverKeeper.
struct KeeperOptions
{
  bool recover = true;           ///< bring a driver that fell back up
  double recover_after = 0.0;    ///< s a driver stays down before this, and between two tries
  int64_t max_retries = 0;       ///< failed steps in a row before it gives up
  double confirm_timeout = 0.0;  ///< s an active driver may wait for its manager to hear it
};

/// Decides, from the driver's lifecycle state, which step comes next. Sends nothing itself.
/**
 * A driver found `inactive` is left alone, since somebody deactivated it (a supervisor that
 * restarts meets a stopped driver this way); only an `inactive` left by the keeper's own
 * configure, or an `unconfigured` one, is brought back. Times are seconds of any steady clock,
 * passed in.
 *
 * \code{.cpp}
 * using rover_can_bus::supervisor::Step;
 * rover_can_bus::supervisor::DriverKeeper keeper({true, 2.0, 5, 10.0});
 * EXPECT_EQ(keeper.decide(0.0, "unconfigured", 0.0, false, true), Step::kConfigure);
 * keeper.done(Step::kConfigure, true, 0.1);
 * EXPECT_EQ(keeper.decide(0.2, "inactive", 0.2, false, true), Step::kActivate);
 * \endcode
 */
class DriverKeeper
{
public:
  explicit DriverKeeper(KeeperOptions options);

  Phase phase() const {return phase_;}

  /// What the keeper does with the driver, in words; empty when nothing special.
  std::string note() const;

  /// New settings, used from the next decision on; the tries counted so far stay.
  void set_options(const KeeperOptions & options) {options_ = options;}

  /// A command is running on this driver: decide nothing meanwhile.
  void hold(bool on) {held_ = on;}

  /// A stop was commanded: the driver stays down until a start is commanded.
  void stop_on_purpose();

  /// A start or restart was commanded: bring the driver up, with fresh tries.
  void start_wanted();

  /// The step to take, or none. `state` is the driver's lifecycle label read at `state_time`,
  /// `confirmed` whether its manager hears it, `may_start` whether the buses before it are up.
  /// At most one step runs at a time: report its end with done().
  std::optional<Step> decide(
    double now, const std::string & state, double state_time, bool confirmed, bool may_start);

  /// The step ended, with success or not.
  void done(Step step, bool ok, double now);

private:
  void on_active(double now, bool confirmed);
  bool may_act(double now, const std::string & state, bool may_start);

  KeeperOptions options_;
  Phase phase_ = Phase::kStarting;
  std::optional<Step> pending_;
  bool held_ = false;
  int64_t retries_ = 0;
  std::optional<double> falls_;  ///< when the driver was first seen down after being up
  bool own_inactive_ = false;    ///< inactive by the keeper's configure, or a start is wanted
  bool left_alone_ = false;      ///< found inactive at the start: somebody stopped it
  double done_at_;
  double not_before_;
  std::optional<double> active_at_;
};

}  // namespace rover_can_bus::supervisor
