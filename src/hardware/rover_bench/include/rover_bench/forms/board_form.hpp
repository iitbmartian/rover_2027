// What a person may type for one board on the Bench: its boxes, the limit of each, and the message
// its command goes out in. No ROS: the values come through FlatParameters.
#pragma once

#include <string>
#include <vector>

namespace rover_bench
{

// The command message of a board's class: Stm32BoardCommand or OdriveAxisCommand.
enum class MessageKind { kStm32, kOdrive };

// One number a person types, named by the field of the command it fills: motor1 or motor2 (their
// duty) of an STM32 board, input_velocity of an ODrive axis.
struct Box
{
  std::string name;
  std::string unit;
  double max = 0.0;            // either way
  double default_value = 0.0;  // what the box starts with
  double max_seconds = 0.0;    // the longest run in which it is not zero

  // Why `value` may not be sent, empty when it may: no number, or beyond max either way.
  std::string problem(double value) const;

  // Why a run of `seconds` in which this box is not zero may not start, empty when it may.
  std::string time_problem(double seconds) const;
};

// The flat parameters a form is read from, `<board>.<key>`: ROS parameters in the bench node, a
// map in the tests. Each throws std::invalid_argument naming a parameter that is not set.
class FlatParameters
{
public:
  virtual ~FlatParameters() = default;
  virtual std::string text(const std::string & name) = 0;
  virtual double number(const std::string & name) = 0;
  virtual std::vector<std::string> texts(const std::string & name) = 0;
};

// The form of one board.
//
//   BoardForm form = BoardForm::from_parameters("fr", parameters);
//   form.box("motor1")->problem(1.5);   // "motor1 is at most 1 duty either way"
//   form.box("input_velocity");         // nullptr: no such box on fr
class BoardForm
{
public:
  // Throws std::invalid_argument for a form that makes no sense: no boxes, a box twice, a box that
  // is no field of the message, a limit or time not above zero, a default beyond the limit.
  BoardForm(std::string board, MessageKind message, std::vector<Box> boxes, double seconds);

  // Reads <board>.message (stm32 or odrive), <board>.seconds, <board>.boxes and, for each box,
  // <board>.<box>.unit, .max, .default and .max_seconds.
  static BoardForm from_parameters(const std::string & board, FlatParameters & parameters);

  const std::string & board() const {return board_;}
  MessageKind message() const {return message_;}
  const std::vector<Box> & boxes() const {return boxes_;}
  double seconds() const {return seconds_;}  // what the time box starts with

  // The box called `name`, nullptr when the board has none.
  const Box * box(const std::string & name) const;

  // "motor1, motor2": the names of the boxes, for a refusal.
  std::string box_names() const;

private:
  void check() const;

  std::string board_;
  MessageKind message_;
  std::vector<Box> boxes_;
  double seconds_;
};

}  // namespace rover_bench
