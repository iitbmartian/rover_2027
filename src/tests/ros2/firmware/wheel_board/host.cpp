// The wheel board on the PC: the portable C of firmware/stm32/common around the two motor duties.
// CAN: id = node << 5 | type.
#include <cmath>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

extern "C" {
#include "../common/command_rules.h"
#include "../common/heartbeat_reply.h"
#include "../common/motor_command.h"
#include "../common/motor_frame.h"
#include "../common/steer_end.h"
}
#include "boards/board_config_fl.h"
#include "host_abi.h"

namespace
{

struct Host
{
  CommandRules rules{};
  SteerEnd end{};
  int16_t drive = 0, steer = 0;
  uint32_t first_reply = 0;
  std::deque<std::vector<uint8_t>> replies;

  void heartbeat(const uint8_t * data, uint32_t length, uint32_t now_ms)
  {
    uint16_t sum = 0;
    if (!heartbeat_request_sum(data, static_cast<uint8_t>(length), &sum)) {
      return;
    }
    if (first_reply == 0) {
      first_reply = now_ms ? now_ms : 1;
    }
    HeartbeatState state{};
    state.restarted = now_ms - first_reply < RESTARTED_HOLD_MS;
    state.motors_timed_out = rules.timed_out;
    std::vector<uint8_t> reply(HEARTBEAT_REPLY_LENGTH);
    heartbeat_reply_pack(
      reply.data(), sum, heartbeat_state_byte(&state), PROTOCOL_VERSION, CONFIG_HASH,
      rules.last_sequence, 0);
    replies.push_back(reply);
  }

  void motors(const uint8_t * data, uint32_t length, uint32_t now_ms)
  {
    int16_t d = 0, s = 0;
    uint8_t sequence = 0;
    if (motor_command_unpack(
        data, static_cast<uint8_t>(length), MOTORS_RAW_MAX, &d, &s, &sequence) &&
      command_rules_accept(&rules, sequence, now_ms))
    {
      drive = d;
      steer = s;
    }
  }
} host;

MotorSample sample_of(const double * values, double current_scale, double rate_scale)
{
  MotorSample sample{};
  sample.board_time = static_cast<uint8_t>(values[0]);
  sample.limit1 = values[1] != 0.0;
  sample.limit2 = values[2] != 0.0;
  sample.current = static_cast<int8_t>(std::lround(values[3] / current_scale));
  sample.encoder = static_cast<uint16_t>(values[4]);
  sample.magnet = static_cast<uint16_t>(values[5]);
  sample.rate = static_cast<int16_t>(std::lround(values[6] / rate_scale));
  return sample;
}

}  // namespace

void board_start(const char *, uint32_t)
{
  host = Host{};
  command_rules_init(&host.rules);
  steer_end_init(&host.end, STEER_ZERO_COUNTS, INVERT_STEER_SENSOR);
}

void board_receive(uint32_t id, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  if (id >> ID_SHIFT != NODE_ID) {
    return;
  }
  const uint32_t type = id & ((1u << ID_SHIFT) - 1u);
  if (type == MOTORS_TYPE) {
    host.motors(data, length, now_ms);
  } else if (type == STEER_END_TYPE) {
    (void)steer_end_take(&host.end, data, static_cast<uint8_t>(length));
  } else if (type == HEARTBEAT_TYPE) {
    host.heartbeat(data, length, now_ms);
  }
}

void board_tick(uint32_t now_ms)
{
  if (command_rules_expired(&host.rules, now_ms, COMMAND_TIMEOUT_MS)) {
    host.drive = host.steer = 0;
  }
}

int board_take(uint32_t * id, uint8_t * data)
{
  if (host.replies.empty()) {
    return -1;
  }
  const auto bytes = host.replies.front();
  host.replies.pop_front();
  *id = NODE_ID << ID_SHIFT | HEARTBEAT_REPLY_TYPE;
  std::memcpy(data, bytes.data(), bytes.size());
  return static_cast<int>(bytes.size());
}

double board_output(const char * name)
{
  return std::string(name) == "drive" ? host.drive : host.steer;
}

int board_encode(const char * message, const double * values, uint8_t * data)
{
  const std::string name(message);
  if (name == "heartbeat_reply") {
    heartbeat_reply_pack(
      data, static_cast<uint16_t>(values[0]), static_cast<uint8_t>(values[1]),
      static_cast<uint8_t>(values[2]), static_cast<uint16_t>(values[3]),
      static_cast<uint8_t>(values[4]), static_cast<uint8_t>(values[5]));
    return HEARTBEAT_REPLY_LENGTH;
  }
  if (name != "motor1_sensors" && name != "motor2_sensors") {
    return -1;
  }
  const bool steering = name == "motor1_sensors";
  const MotorSample sample = sample_of(
    values,
    steering ? MOTOR1_SENSORS_CURRENT_SCALE : MOTOR2_SENSORS_CURRENT_SCALE,
    steering ? MOTOR1_SENSORS_RATE_SCALE : MOTOR2_SENSORS_RATE_SCALE);
  motor_frame_pack(&sample, data);
  return MOTOR_FRAME_LENGTH;
}

int board_decode(const char * message, const uint8_t * data, uint32_t length, double * values)
{
  if (std::string(message) == "motors") {
    int16_t drive = 0, steer = 0;
    uint8_t sequence = 0;
    if (!motor_command_unpack(
        data, static_cast<uint8_t>(length), MOTORS_RAW_MAX, &drive, &steer, &sequence))
    {
      return -1;
    }
    values[0] = drive;
    values[1] = steer;
    values[2] = sequence;
    return 0;
  }
  if (std::string(message) == "steer_end") {
    // the bytes as they arrive: which values the board ignores is test_common_steer_end.py's
    if (length != STEER_END_LENGTH) {
      return -1;
    }
    values[0] = data[0] | data[1] << 8;
    values[1] = data[2];
    values[2] = data[3];
    return 0;
  }
  uint16_t sum = 0;
  if (std::string(message) != "heartbeat" || length != HEARTBEAT_LENGTH ||
    !heartbeat_request_sum(data, static_cast<uint8_t>(length), &sum))
  {
    return -1;
  }
  values[0] = data[0];
  values[1] = data[1];
  return 0;
}
