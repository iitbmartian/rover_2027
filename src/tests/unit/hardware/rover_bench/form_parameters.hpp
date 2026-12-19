// The flat parameters of a form from a map, as the bench node reads them from ROS parameters, and
// the forms the tests share: an STM32 board with two duty boxes and an ODrive axis.
#pragma once

#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_bench/forms/board_form.hpp"

namespace rover_bench_test
{

// FlatParameters from maps; a name that is not there throws as an unset parameter would.
class MapParameters : public rover_bench::FlatParameters
{
public:
  std::map<std::string, std::string> texts_;
  std::map<std::string, double> numbers_;
  std::map<std::string, std::vector<std::string>> lists_;

  std::string text(const std::string & name) override {return find(texts_, name);}
  double number(const std::string & name) override {return find(numbers_, name);}
  std::vector<std::string> texts(const std::string & name) override {return find(lists_, name);}

private:
  template<typename Map>
  static typename Map::mapped_type find(const Map & map, const std::string & name)
  {
    const auto found = map.find(name);
    if (found == map.end()) {
      throw std::invalid_argument("parameter " + name + " is not set");
    }
    return found->second;
  }
};

// fr as configs/bench/boards.yaml has it: motor1 at most 5 s, motor2 at most 600 s.
inline MapParameters stm32_parameters()
{
  MapParameters p;
  p.texts_ = {{"fr.message", "stm32"}, {"fr.motor1.unit", "duty"}, {"fr.motor2.unit", "duty"}};
  p.lists_ = {{"fr.boxes", {"motor1", "motor2"}}};
  p.numbers_ = {
    {"fr.seconds", 2.0},
    {"fr.motor1.max", 1.0}, {"fr.motor1.default", 0.2}, {"fr.motor1.max_seconds", 5.0},
    {"fr.motor2.max", 1.0}, {"fr.motor2.default", 0.2}, {"fr.motor2.max_seconds", 600.0}};
  return p;
}

// shoulder: input_velocity at most 0.5 turn/s for 2 s.
inline MapParameters odrive_parameters()
{
  MapParameters p;
  p.texts_ = {{"shoulder.message", "odrive"}, {"shoulder.input_velocity.unit", "turn/s"}};
  p.lists_ = {{"shoulder.boxes", {"input_velocity"}}};
  p.numbers_ = {
    {"shoulder.seconds", 1.0}, {"shoulder.input_velocity.max", 0.5},
    {"shoulder.input_velocity.default", 0.2}, {"shoulder.input_velocity.max_seconds", 2.0}};
  return p;
}

inline rover_bench::BoardForm stm32_form()
{
  auto p = stm32_parameters();
  return rover_bench::BoardForm::from_parameters("fr", p);
}

inline rover_bench::BoardForm odrive_form()
{
  auto p = odrive_parameters();
  return rover_bench::BoardForm::from_parameters("shoulder", p);
}

}  // namespace rover_bench_test
