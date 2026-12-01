// What the wheel boards send and are sent, and whether they answer the heartbeat. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_actuation/codec.hpp"

namespace rover_actuation
{

constexpr std::size_t kWheels = 4;
// the order of the arrays of rover_msgs/DriveCommand
constexpr std::array<const char *, kWheels> kWheelNames{"fr", "fl", "br", "bl"};

struct Message
{
  uint8_t type = 0;
  uint8_t length = 0;  // shorter frames of this type are not read
  std::vector<Field> fields;
};

using Values = std::array<int32_t, 4>;

// The fields (at most four) as whole numbers, in their order. nullopt when the frame is too short,
// or a value is not finite or does not fit in int32.
std::optional<Values> read(const Message & message, const Data & data, int length);

// The data of a message holding these values, one per field. nullopt when one does not fit.
std::optional<Data> write(const Message & message, const std::vector<double> & values);

// Why one array pair of a drive command is refused, empty when it may be sent.
std::string refusal(
  const std::string & name, std::size_t directions, const std::vector<int32_t> & pwm,
  int32_t pwm_max);

// One board: it is sent two numbers and has to answer with their sum.
class Heartbeat
{
public:
  enum class State {kOk, kSilent, kWrong};

  void start(double now, double timeout);  // s; silent only after timeout without a right answer
  void sent(int64_t sum);                  // the answer now expected
  // An answer to the newest heartbeat or the one before it is right: it may be late by one.
  void reply(int64_t sum, double now);
  State state(double now) const;

private:
  std::optional<int64_t> expected_, previous_;
  double timeout_ = 0.0;
  double good_ = 0.0;  // time of the last right answer
  bool wrong_ = false;  // the last answer was wrong
};

}  // namespace rover_actuation
