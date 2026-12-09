// What a person's start, stop and restart do, and the choice of boards that is kept. No ROS.
//
// The whole stack is the lifecycle of the driver, single boards its gate. A command ends with one
// answer, also when the driver does not reply. What was chosen for a board is applied again when
// the driver reports otherwise, which is what it does after a restart.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace rover_can
{

enum class StackState {kUnconfigured, kInactive, kActive, kOther};
enum class Transition {kConfigure, kActivate, kDeactivate};

// The driver, as far as control needs it. Every call ends in its callback, at once or later; a
// service that is not there answers with a failure.
class DriverLinks
{
public:
  virtual ~DriverLinks() = default;
  virtual void get_state(std::function<void(std::optional<StackState>)> done) = 0;
  virtual void change_state(Transition transition, std::function<void(bool)> done) = 0;
  virtual void set_boards(
    const std::vector<std::string> & boards, bool enable,
    std::function<void(bool, const std::string &)> done) = 0;
  virtual void give_up() = 0;  // the answers still waited for will not be used
};

struct ControlOptions
{
  double timeout = 3.0;         // s for one answer of the driver
  double restart_pause = 0.5;   // s between the stop and the start of a restart
  double reapply_period = 1.0;  // s between attempts to apply the choice of boards again
};

class Controller
{
public:
  using Done = std::function<void(bool success, const std::string & message)>;
  using Note = std::function<void(const std::string &)>;  // something done without a command

  // Throws std::invalid_argument whose message starts with the parameter name.
  Controller(
    const ControlOptions & options, std::vector<std::string> boards, DriverLinks & links,
    Note note);

  // action: start, stop or restart. boards empty: the whole stack. done is called exactly once.
  void command(
    const std::string & action, const std::vector<std::string> & boards, double now, Done done);

  // Why these boards cannot be named, empty when they can.
  std::string unknown(const std::vector<std::string> & boards) const;

  // The driver said which boards its gate holds back.
  void report_gate(const std::set<std::string> & stopped);
  // The driver said whether it is deactivated.
  void report_stack(bool stopped);
  // Nothing is heard from the driver. The boards held back stay shown as such.
  void driver_gone();

  void tick(double now);  // timeouts, the pause of a restart, applying the choice again

  bool busy() const {return static_cast<bool>(done_);}
  bool is_stopped(const std::string & board) const;
  const std::map<std::string, bool> & choices() const {return choices_;}  // board -> enabled

private:
  using Then = std::function<void()>;

  void stop_stack(Then then);
  void start_stack(Then then);
  void transition(Transition transition, Then then);
  void gate(const std::vector<std::string> & boards, bool enable, Then then);
  void pause(Then then);
  void finish(bool success, const std::string & message);
  void reapply();
  void keep(const std::vector<std::string> & boards, bool enable);

  // A callback that counts only while it is the answer waited for.
  template<typename ... Args, typename F>
  std::function<void(Args...)> answer(F f)
  {
    const uint64_t id = ++call_;
    deadline_ = now_ + options_.timeout;
    return [this, id, f](Args... args) {
             if (id == call_ && done_) {
               ++call_;
               deadline_.reset();
               f(args ...);
             }
           };
  }

  ControlOptions options_;
  std::vector<std::string> boards_;
  DriverLinks & links_;
  Note note_;
  Done done_;
  double now_ = 0.0;
  uint64_t call_ = 0;
  std::optional<double> deadline_;
  std::optional<double> resume_at_;
  Then resume_;
  std::string what_;  // the command running, for its answer
  std::map<std::string, bool> choices_;
  std::set<std::string> held_;  // by the driver's gate, as last known
  bool gate_reported_ = false;  // by a driver that is still there
  bool stack_stopped_ = false;
  double next_apply_ = 0.0;
};

// "fr,fl" or "fr, fl" -> {fr, fl}
std::set<std::string> split_names(const std::string & list);
std::string join_names(const std::vector<std::string> & names);

}  // namespace rover_can
