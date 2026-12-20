// The bytes of the wheel frames of wheel_layout.hpp, little endian, as struct.pack makes them.
#pragma once

#include <cstdint>
#include <vector>

namespace fakes
{

/// Appends `value` as two little endian bytes.
inline void put16(std::vector<uint8_t> & out, int value)
{
  out.push_back(static_cast<uint8_t>(value & 0xFF));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
}

/// A sensors frame (type 4): raw values of the four int16 fields.
inline std::vector<uint8_t> sensors_bytes(
  int drive_current = 100, int steer_current = 0, int velocity = 2000, int angle = 5000)
{
  std::vector<uint8_t> out;
  for (const int value : {drive_current, steer_current, velocity, angle}) {
    put16(out, value);
  }
  return out;
}

/// A heartbeat reply (type 6): sum 0, then the state byte, protocol, hash, sequence, overflows.
inline std::vector<uint8_t> reply_bytes(
  int state = 0, int protocol = 1, int hash = 0, int sequence = 7, int overflows = 0)
{
  std::vector<uint8_t> out;
  put16(out, 0);
  out.push_back(static_cast<uint8_t>(state));
  out.push_back(static_cast<uint8_t>(protocol));
  put16(out, hash);
  out.push_back(static_cast<uint8_t>(sequence));
  out.push_back(static_cast<uint8_t>(overflows));
  return out;
}

/// A motors frame (type 9, sent to the board): drive and steer raw, then the sequence.
inline std::vector<uint8_t> motors_bytes(int drive, int steer, int sequence)
{
  std::vector<uint8_t> out;
  put16(out, drive);
  put16(out, steer);
  out.push_back(static_cast<uint8_t>(sequence));
  return out;
}

}  // namespace fakes
