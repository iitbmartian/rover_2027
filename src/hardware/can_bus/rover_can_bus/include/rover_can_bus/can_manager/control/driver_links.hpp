// How Controller reaches the driver: the lifecycle states and transitions it knows, and the
// interface it calls. No ROS.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace rover_can_bus
{

enum class StackState {kUnconfigured, kInactive, kActive, kOther};
enum class Transition {kConfigure, kActivate, kDeactivate};

// The driver, as far as control needs it. Every call ends in its callback, at once or later; a
// service that is not there answers with a failure.
//
// Example (a fake in a test):
//   class FakeLinks : public DriverLinks {
//     void get_state(std::function<void(std::optional<StackState>)> done) override {
//       done(StackState::kActive);
//     }
//     ...
//   };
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

}  // namespace rover_can_bus
