#include "rover_can_bus/codec/heartbeat_logic.hpp"

namespace rover_can_bus::codec
{

int64_t reply_sum(int64_t sum, const Field & reply)
{
  const bool is_unsigned = reply.type == Type::kUint8 || reply.type == Type::kUint16;
  if (!is_unsigned) {
    return sum;
  }
  return sum & ((int64_t{1} << (8 * size_of(reply.type))) - 1);
}

}  // namespace rover_can_bus::codec
