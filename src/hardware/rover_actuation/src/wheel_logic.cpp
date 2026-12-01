#include "rover_actuation/wheel_logic.hpp"

#include <cmath>
#include <limits>

namespace rover_actuation
{

std::optional<Values> read(const Message & message, const Data & data, int length)
{
  Values values{};
  if (length < message.length || message.fields.size() > values.size()) {
    return std::nullopt;
  }
  for (std::size_t i = 0; i < message.fields.size(); ++i) {
    const auto value = decode(data, length, message.fields[i]);
    if (!value || std::abs(*value) > std::numeric_limits<int32_t>::max()) {
      return std::nullopt;
    }
    values[i] = static_cast<int32_t>(std::llround(*value));
  }
  return values;
}

std::optional<Data> write(const Message & message, const std::vector<double> & values)
{
  if (values.size() != message.fields.size()) {
    return std::nullopt;
  }
  Data data{};
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (!encode(data, message.fields[i], values[i])) {
      return std::nullopt;
    }
  }
  return data;
}

std::string refusal(
  const std::string & name, std::size_t directions, const std::vector<int32_t> & pwm,
  int32_t pwm_max)
{
  if (directions != kWheels || pwm.size() != kWheels) {
    return name + " needs four directions and four pwm values";
  }
  for (const int32_t value : pwm) {
    if (value < 0 || value > pwm_max) {
      return name + " pwm " + std::to_string(value) + " is outside 0.." + std::to_string(pwm_max);
    }
  }
  return "";
}

void Heartbeat::start(double now, double timeout)
{
  good_ = now;
  timeout_ = timeout;
}

void Heartbeat::sent(int64_t sum)
{
  previous_ = expected_;
  expected_ = sum;
}

void Heartbeat::reply(int64_t sum, double now)
{
  wrong_ = !(expected_ == sum || previous_ == sum);
  if (!wrong_) {
    good_ = now;
  }
}

Heartbeat::State Heartbeat::state(double now) const
{
  if (wrong_) {
    return State::kWrong;
  }
  return now - good_ > timeout_ ? State::kSilent : State::kOk;
}

}  // namespace rover_actuation
