#include "rover_bench/forms/board_form.hpp"

#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace rover_bench
{

namespace
{

// The boxes each message has a field for.
const std::set<std::string> & fields_of(MessageKind message)
{
  static const std::set<std::string> stm32{"motor1", "motor2"};
  static const std::set<std::string> stm32_servo{"motor1", Box::kServo};
  static const std::set<std::string> odrive{Box::kVelocity};
  switch (message) {
    case MessageKind::kStm32:
      return stm32;
    case MessageKind::kStm32Servo:
      return stm32_servo;
    case MessageKind::kOdrive:
      break;
  }
  return odrive;
}

MessageKind message_of(const std::string & board, const std::string & name)
{
  if (name == "stm32") {
    return MessageKind::kStm32;
  }
  if (name == "stm32_servo") {
    return MessageKind::kStm32Servo;
  }
  if (name == "odrive") {
    return MessageKind::kOdrive;
  }
  throw std::invalid_argument(board + ".message is " + name + ": stm32, stm32_servo or odrive");
}

}  // namespace

std::string Box::problem(double value) const
{
  if (!std::isfinite(value)) {
    return name + " is not a number";
  }
  if (name == kVelocity) {
    // the frame carries a float32: a larger speed would go out as infinity
    constexpr double kLargest = std::numeric_limits<float>::max();
    return std::abs(value) > kLargest ? name + " does not fit the float32 of the frame" : "";
  }
  if (position()) {
    return value < 0.0 || value > 1.0 ? name + " is a position, 0 to 1" : "";
  }
  return std::abs(value) > 1.0 ? name + " is a duty, -1 to 1" : "";
}

BoardForm::BoardForm(std::string board, MessageKind message, std::vector<Box> boxes)
: board_(std::move(board)), message_(message), boxes_(std::move(boxes))
{
  check();
}

BoardForm BoardForm::from_parameters(const std::string & board, FlatParameters & parameters)
{
  const std::string at = board + ".";
  std::vector<Box> boxes;
  for (const auto & name : parameters.texts(at + "boxes")) {
    Box box;
    box.name = name;
    boxes.push_back(box);
  }
  return BoardForm(board, message_of(board, parameters.text(at + "message")), std::move(boxes));
}

const Box * BoardForm::box(const std::string & name) const
{
  for (const auto & box : boxes_) {
    if (box.name == name) {
      return &box;
    }
  }
  return nullptr;
}

std::string BoardForm::box_names() const
{
  std::string names;
  for (const auto & box : boxes_) {
    names += (names.empty() ? "" : ", ") + box.name;
  }
  return names;
}

void BoardForm::check() const
{
  const auto refuse = [this](const std::string & why) {
      throw std::invalid_argument(board_ + ": " + why);
    };
  if (boxes_.empty()) {
    refuse("no boxes");
  }
  std::set<std::string> seen;
  for (const auto & box : boxes_) {
    if (!seen.insert(box.name).second) {
      refuse(box.name + " is given twice");
    }
    if (fields_of(message_).count(box.name) == 0) {
      refuse(box.name + " is no field of its command message");
    }
  }
}

}  // namespace rover_bench
