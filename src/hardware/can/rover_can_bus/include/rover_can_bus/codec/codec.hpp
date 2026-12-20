// Values in and out of CAN frame bytes, by a layout that comes from parameters. Little endian.
// No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rover_can_bus::codec
{

using Data = std::array<uint8_t, 8>;

enum class Type {kUint8, kInt8, kUint16, kInt16, kUint32, kInt32, kFloat32};

struct Field
{
  int offset = 0;       // first byte
  Type type = Type::kUint8;
  double scale = 1.0;   // value = raw * scale
  uint32_t mask = 0xFFFFFFFF;  // bits of the raw bytes that count; decode shifts them down to bit 0
};

// "uint8", "int8", "uint16", "int16", "uint32", "int32", "float32"; nullopt for anything else.
std::optional<Type> type_from_name(const std::string & name);

int size_of(Type type);

// Bits a masked value sits above bit 0: the lowest set bit of the mask, 0 for no mask bit.
int shift_of(uint32_t mask);

// nullopt when the field does not lie inside length bytes, or the value is not finite. The bits of
// the mask are shifted down to bit 0 (a mask of 0x40 reads 0 or 1).
std::optional<double> decode(const Data & data, int length, const Field & field);

// One frame of a board: its message type, data bytes and the fields in them.
struct Message
{
  uint8_t type = 0;
  uint8_t length = 0;  // shorter frames of this type are not read
  std::vector<Field> fields;
};

using Values = std::array<int32_t, 8>;

// The fields (at most eight) as whole numbers, in their order. nullopt when the frame is too short,
// or a value is not finite or does not fit in int32.
std::optional<Values> read(const Message & message, const Data & data, int length);

// The data of a message holding these values, one per field. nullopt when one does not fit.
std::optional<Data> write(const Message & message, const std::vector<double> & values);

// The fields of a received frame as whole numbers. nullopt when the frame is too short, or a value
// does not fit 0..max.
std::optional<Values> reading(
  const Message & message, const Data & data, int length, int32_t max);

// False, leaving data alone, when the value is not finite or does not fit the field: never wrapped.
// Integer fields are rounded to the nearest raw value. A masked field takes 0 up to the mask
// shifted down, and only the bits of its mask change in data: the others are kept.
bool encode(Data & data, const Field & field, double value);

}  // namespace rover_can_bus::codec
