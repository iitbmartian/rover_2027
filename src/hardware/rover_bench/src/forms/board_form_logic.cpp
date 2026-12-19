#include "rover_bench/forms/board_form.hpp"

#include <cmath>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace rover_bench
{

namespace
{

constexpr double kSlack = 1e-9;  // a typed limit, 0.2, is taken as 0.2

// The boxes each message has a field for.
const std::set<std::string> & fields_of(MessageKind message)
{
  static const std::set<std::string> stm32{"motor1", "motor2"};
  static const std::set<std::string> odrive{"input_velocity"};
  return message == MessageKind::kStm32 ? stm32 : odrive;
}

MessageKind message_of(const std::string & board, const std::string & name)
{
  if (name == "stm32") {
    return MessageKind::kStm32;
  }
  if (name == "odrive") {
    return MessageKind::kOdrive;
  }
  throw std::invalid_argument(board + ".message is " + name + ": stm32 or odrive");
}

std::string number_text(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

}  // namespace

std::string Box::problem(double value) const
{
  if (!std::isfinite(value)) {
    return name + " is not a number";
  }
  if (std::abs(value) > max + kSlack) {
    return name + " is at most " + number_text(max) + " " + unit + " either way";
  }
  return "";
}

std::string Box::time_problem(double seconds) const
{
  if (seconds > max_seconds + kSlack) {
    return "a run of " + name + " lasts at most " + number_text(max_seconds) + " s";
  }
  return "";
}

BoardForm::BoardForm(
  std::string board, MessageKind message, std::vector<Box> boxes, double seconds)
: board_(std::move(board)), message_(message), boxes_(std::move(boxes)), seconds_(seconds)
{
  check();
}

BoardForm BoardForm::from_parameters(const std::string & board, FlatParameters & parameters)
{
  const std::string at = board + ".";
  std::vector<Box> boxes;
  for (const auto & name : parameters.texts(at + "boxes")) {
    const std::string key = at + name + ".";
    Box box;
    box.name = name;
    box.unit = parameters.text(key + "unit");
    box.max = parameters.number(key + "max");
    box.default_value = parameters.number(key + "default");
    box.max_seconds = parameters.number(key + "max_seconds");
    boxes.push_back(box);
  }
  return BoardForm(
    board, message_of(board, parameters.text(at + "message")), std::move(boxes),
    parameters.number(at + "seconds"));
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
  if (!(seconds_ > 0.0)) {
    refuse("seconds must be above 0");
  }
  std::set<std::string> seen;
  for (const auto & box : boxes_) {
    if (!seen.insert(box.name).second) {
      refuse(box.name + " is given twice");
    }
    if (fields_of(message_).count(box.name) == 0) {
      refuse(box.name + " is no field of its command message");
    }
    if (!(box.max > 0.0) || !(box.max_seconds > 0.0)) {
      refuse(box.name + ": max and max_seconds must be above 0");
    }
    if (!box.problem(box.default_value).empty()) {
      refuse(box.name + ": the default is beyond max");
    }
  }
}

}  // namespace rover_bench
