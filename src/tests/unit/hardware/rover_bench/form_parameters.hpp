// The flat parameters of a form from a map, as the bench node reads them from ROS parameters, and
// the forms the tests share: an STM32 board with two duty boxes, a gripper and an ODrive axis.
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
  std::map<std::string, std::vector<std::string>> lists_;

  std::string text(const std::string & name) override {return find(texts_, name);}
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

// fr as configs/bench/boards.yaml has it: two duty boxes.
inline MapParameters stm32_parameters()
{
  MapParameters p;
  p.texts_ = {{"fr.message", "stm32"}};
  p.lists_ = {{"fr.boxes", {"motor1", "motor2"}}};
  return p;
}

// gripper: a duty and a servo position.
inline MapParameters servo_parameters()
{
  MapParameters p;
  p.texts_ = {{"gripper.message", "stm32_servo"}};
  p.lists_ = {{"gripper.boxes", {"motor1", "servo"}}};
  return p;
}

// shoulder: the speed of the axis.
inline MapParameters odrive_parameters()
{
  MapParameters p;
  p.texts_ = {{"shoulder.message", "odrive"}};
  p.lists_ = {{"shoulder.boxes", {"input_velocity"}}};
  return p;
}

inline rover_bench::BoardForm stm32_form()
{
  auto p = stm32_parameters();
  return rover_bench::BoardForm::from_parameters("fr", p);
}

inline rover_bench::BoardForm servo_form()
{
  auto p = servo_parameters();
  return rover_bench::BoardForm::from_parameters("gripper", p);
}

inline rover_bench::BoardForm odrive_form()
{
  auto p = odrive_parameters();
  return rover_bench::BoardForm::from_parameters("shoulder", p);
}

}  // namespace rover_bench_test
