// Values in and out of CAN frame bytes, by a layout that comes from parameters. Little endian. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace rover_actuation
{

using Data = std::array<uint8_t, 8>;

enum class Type {kUint8, kInt8, kUint16, kInt16, kUint32, kInt32, kFloat32};

struct Field
{
  int offset = 0;       // first byte
  Type type = Type::kUint8;
  double scale = 1.0;   // value = raw * scale
};

// "uint8", "int8", "uint16", "int16", "uint32", "int32", "float32"; nullopt for anything else.
std::optional<Type> type_from_name(const std::string & name);

int size_of(Type type);

// nullopt when the field does not lie inside length bytes, or the value is not finite.
std::optional<double> decode(const Data & data, int length, const Field & field);

// False, leaving data alone, when the value is not finite or does not fit the field: never wrapped.
// Integer fields are rounded to the nearest raw value.
bool encode(Data & data, const Field & field, double value);

}  // namespace rover_actuation
