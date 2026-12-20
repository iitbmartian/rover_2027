// What the two STM32 field tables share: one motor of the state and one motor of the command, by the
// name of a field without its motor, such as encoder or duty. Stm32Fields and Stm32ServoFields hold
// the motors of their board and call these.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rover_msgs/msg/stm32_motor_command.hpp"
#include "rover_msgs/msg/stm32_motor_state.hpp"

namespace rover_can_boards
{

// A float the board does not send is NaN, an integer -1; a limit is 1 pressed, 0 released.
//
// Example:
//   Stm32Motor::State motor = Stm32Motor::blank();
//   Stm32Motor::set(motor, "encoder", 12.0, stamp);       // true: encoder.count, the stamp is set
//   Stm32Motor::set(motor, "encoder_range", 65536.0, {}); // true: encoder.range, no stamp
//   Stm32Motor::set(motor, "angle", 1.0, stamp);          // false: no such field
//   Stm32Motor::names("motor1");                          // "motor1.current", "motor1.limit1", ...
//   Stm32Motor::split("motor2.encoder", number, field);   // true: 2 and "encoder"
class Stm32Motor
{
public:
  using State = rover_msgs::msg::Stm32MotorState;
  using Command = rover_msgs::msg::Stm32MotorCommand;
  using Time = builtin_interfaces::msg::Time;

  // A motor with every value blank.
  static State blank();

  // Sets the field and, for a value that is not a limit or a range, the stamp. False, changing
  // nothing, for a name that is no field of a motor.
  static bool set(State & motor, const std::string & field, double value, const Time & stamp);

  // The state fields of one motor, with the prefix and a dot before each: motor1.current, ...
  static std::vector<std::string> names(const std::string & prefix);

  // "motor1.encoder" to 1 and "encoder"; false for any other name.
  static bool split(const std::string & name, int & number, std::string & field);

  // The duty of a motor command; empty when it is NaN (not set).
  static std::optional<double> duty(const Command & command);

  // True when at least one of the duties is set and every duty that is set is 0.
  static bool all_zero(const std::vector<std::optional<double>> & duties);
};

}  // namespace rover_can_boards
