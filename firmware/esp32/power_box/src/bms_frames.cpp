#include "bms_frames.h"

#include <string.h>

const uint8_t BmsFrames::COMMANDS[5] = {0x90, 0x92, 0x93, 0x94, 0x95};

namespace
{
uint8_t checksum(const uint8_t * frame)
{
  uint8_t sum = 0;
  for (size_t i = 0; i < BmsFrames::FRAME_LENGTH - 1; i++) {
    sum = static_cast<uint8_t>(sum + frame[i]);
  }
  return sum;
}

uint16_t word(const uint8_t * d) {return static_cast<uint16_t>((d[0] << 8) | d[1]);}
}  // namespace

void BmsFrames::request(uint8_t cmd, uint8_t out[FRAME_LENGTH])
{
  memset(out, 0, FRAME_LENGTH);
  out[0] = 0xA5;
  out[1] = 0x40;
  out[2] = cmd;
  out[3] = 0x08;
  out[12] = checksum(out);
}

void BmsFrames::push(const uint8_t * data, size_t length, uint32_t now_ms)
{
  for (size_t i = 0; i < length; i++) {
    buffer_[length_++] = data[i];
    while (length_ >= FRAME_LENGTH) {
      if (buffer_[0] == 0xA5 && buffer_[1] == 0x01 && buffer_[3] == 0x08 &&
        checksum(buffer_) == buffer_[12])
      {
        handle(buffer_[2], buffer_ + 4);
        heard_ = true;
        last_ms_ = now_ms;
        frames_++;
        memmove(buffer_, buffer_ + FRAME_LENGTH, length_ - FRAME_LENGTH);
        length_ -= FRAME_LENGTH;
      } else {
        memmove(buffer_, buffer_ + 1, length_ - 1);
        length_--;
      }
    }
  }
}

float BmsFrames::age_seconds(uint32_t now_ms) const
{
  if (!heard_) {
    return -1.0f;
  }
  return static_cast<float>(static_cast<uint32_t>(now_ms - last_ms_)) / 1000.0f;
}

bool BmsFrames::alive(uint32_t now_ms) const
{
  return heard_ && static_cast<uint32_t>(now_ms - last_ms_) <= BMS_TIMEOUT_MS;
}

void BmsFrames::handle(uint8_t cmd, const uint8_t * d)
{
  switch (cmd) {
    case 0x90:
      readings_.pack_voltage = word(d) / 10.0f;
      // the BMS sends (raw - 30000) x 0.1 A, negative while discharging; readers want the opposite
      readings_.current = (30000 - static_cast<int>(word(d + 4))) / 10.0f;
      readings_.soc = word(d + 6) / 10.0f;
      break;
    case 0x92:
      readings_.temperature_max = static_cast<float>(static_cast<int>(d[0]) - 40);
      readings_.temperature_min = static_cast<float>(static_cast<int>(d[2]) - 40);
      break;
    case 0x93:
      readings_.charge_mos = d[1] ? 1 : 0;
      readings_.discharge_mos = d[2] ? 1 : 0;
      readings_.remaining_capacity = static_cast<float>(
        (static_cast<uint32_t>(d[4]) << 24) | (static_cast<uint32_t>(d[5]) << 16) |
        (static_cast<uint32_t>(d[6]) << 8) | static_cast<uint32_t>(d[7])) / 1000.0f;
      break;
    case 0x94:
      readings_.cycles = word(d + 5);
      break;
    case 0x95: {  // three cells a frame, the frame number starts at 1
        const int base = (static_cast<int>(d[0]) - 1) * 3;
        for (int i = 0; i < 3; i++) {
          const int cell = base + i;
          if (cell >= 0 && cell < CELL_COUNT) {
            readings_.cell_voltage[cell] = word(d + 1 + 2 * i) / 1000.0f;
          }
        }
        break;
      }
    default:  // a good frame of a command the packet has no field for
      break;
  }
}

void BmsPoller::start(uint32_t now_ms)
{
  round_start_ms_ = now_ms;
  next_ = 0;
}

bool BmsPoller::due(uint32_t now_ms, uint8_t * cmd)
{
  const uint32_t since = now_ms - round_start_ms_;
  if (next_ == BmsFrames::COMMAND_COUNT) {
    if (since < BMS_POLL_PERIOD_MS) {
      return false;
    }
    round_start_ms_ = now_ms;
    next_ = 0;
    return due(now_ms, cmd);
  }
  if (since < next_ * static_cast<uint32_t>(BMS_REQUEST_GAP_MS)) {
    return false;
  }
  *cmd = BmsFrames::COMMANDS[next_++];
  return true;
}
