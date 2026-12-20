// What a person may type for one board on the Bench: its boxes and the message its command goes out
// in. No ROS: the values come through FlatParameters. The Bench sets no limit on duty or time;
// a box refuses only a value that cannot be sent.
#pragma once

#include <string>
#include <vector>

namespace rover_bench
{

// The command message of a board's class: Stm32BoardCommand, Stm32ServoBoardCommand or
// OdriveBoardCommand.
enum class MessageKind { kStm32, kStm32Servo, kOdrive };

// One number a person types, named by the field of the command it fills: motor1 or motor2 (their
// duty) or servo of an STM32 board with a servo, input_velocity of an ODrive axis. The servo is a
// position, 0 to 1 of its range: 0 is an end and no stop, and after a run the servo stays where
// it is.
struct Box
{
  static constexpr char kServo[] = "servo";
  static constexpr char kVelocity[] = "input_velocity";

  std::string name;

  // True for a box that is a position, so it moves at any value and zeros leave it out.
  bool position() const {return name == kServo;}

  // Why `value` may not be sent, empty when it may: no number, a duty beyond -1 to 1, a position
  // outside 0 to 1, or a speed that does not fit the float32 of the frame.
  std::string problem(double value) const;
};

// The flat parameters a form is read from, `<board>.<key>`: ROS parameters in the bench node, a
// map in the tests. Each throws std::invalid_argument naming a parameter that is not set.
class FlatParameters
{
public:
  virtual ~FlatParameters() = default;
  virtual std::string text(const std::string & name) = 0;
  virtual std::vector<std::string> texts(const std::string & name) = 0;
};

// The form of one board.
//
//   BoardForm form = BoardForm::from_parameters("fr", parameters);
//   form.box("motor1")->problem(1.5);   // "motor1 is a duty, -1 to 1"
//   form.box("input_velocity");         // nullptr: no such box on fr
class BoardForm
{
public:
  // Throws std::invalid_argument for a form that makes no sense: no boxes, a box twice, a box that
  // is no field of the message.
  BoardForm(std::string board, MessageKind message, std::vector<Box> boxes);

  // Reads <board>.message (stm32, stm32_servo or odrive) and <board>.boxes.
  static BoardForm from_parameters(const std::string & board, FlatParameters & parameters);

  const std::string & board() const {return board_;}
  MessageKind message() const {return message_;}
  const std::vector<Box> & boxes() const {return boxes_;}

  // The box called `name`, nullptr when the board has none.
  const Box * box(const std::string & name) const;

  // "motor1, motor2": the names of the boxes, for a refusal.
  std::string box_names() const;

private:
  void check() const;

  std::string board_;
  MessageKind message_;
  std::vector<Box> boxes_;
};

}  // namespace rover_bench
