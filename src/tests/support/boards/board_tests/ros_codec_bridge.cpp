// C entry points to the ROS codec, so the board tests can call it. type is the order of
// codec::Type.
#include <algorithm>
#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

namespace codec = rover_can_bus::codec;

namespace
{

codec::Field field(int offset, int type, double scale, uint32_t mask)
{
  return {offset, static_cast<codec::Type>(type), scale, mask};
}

}  // namespace

extern "C" int ros_encode(
  int offset, int type, double scale, uint32_t mask, double value, uint8_t * data)
{
  codec::Data bytes{};
  std::copy(data, data + 8, bytes.begin());
  const bool done = codec::encode(bytes, field(offset, type, scale, mask), value);
  std::copy(bytes.begin(), bytes.end(), data);
  return done ? 1 : 0;
}

extern "C" int ros_decode(
  int offset, int type, double scale, uint32_t mask, const uint8_t * data, int length,
  double * value)
{
  codec::Data bytes{};
  std::copy(data, data + 8, bytes.begin());
  const auto read = codec::decode(bytes, length, field(offset, type, scale, mask));
  if (read) {
    *value = *read;
  }
  return read ? 1 : 0;
}
