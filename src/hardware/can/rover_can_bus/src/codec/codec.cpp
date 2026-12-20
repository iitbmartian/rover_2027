#include "rover_can_bus/codec/codec.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace rover_can_bus::codec
{

namespace
{

bool is_signed(Type type)
{
  return type == Type::kInt8 || type == Type::kInt16 || type == Type::kInt32;
}

// True when the field lies inside the first length bytes.
bool inside(const Field & field, int length)
{
  return field.offset >= 0 && field.offset + size_of(field.type) <= length && length <= 8;
}

}  // namespace

std::optional<Type> type_from_name(const std::string & name)
{
  if (name == "uint8") {return Type::kUint8;}
  if (name == "int8") {return Type::kInt8;}
  if (name == "uint16") {return Type::kUint16;}
  if (name == "int16") {return Type::kInt16;}
  if (name == "uint32") {return Type::kUint32;}
  if (name == "int32") {return Type::kInt32;}
  if (name == "float32") {return Type::kFloat32;}
  return std::nullopt;
}

int shift_of(uint32_t mask)
{
  int shift = 0;
  while (mask != 0 && (mask & 1U) == 0) {
    mask >>= 1;
    ++shift;
  }
  return shift;
}

int size_of(Type type)
{
  switch (type) {
    case Type::kUint8:
    case Type::kInt8:
      return 1;
    case Type::kUint16:
    case Type::kInt16:
      return 2;
    default:
      return 4;
  }
}

std::optional<double> decode(const Data & data, int length, const Field & field)
{
  if (!inside(field, length)) {
    return std::nullopt;
  }
  const int size = size_of(field.type);
  uint32_t bits = 0;
  for (int i = 0; i < size; ++i) {
    bits |= static_cast<uint32_t>(data[field.offset + i]) << (8 * i);
  }
  const bool masked = field.mask != 0xFFFFFFFF;
  if (masked) {
    bits = (bits & field.mask) >> shift_of(field.mask);
  }
  double raw = bits;
  if (field.type == Type::kFloat32) {
    float number;
    std::memcpy(&number, &bits, sizeof number);
    raw = number;
  } else if (!masked && is_signed(field.type) && (bits >> (8 * size - 1)) != 0) {
    raw -= std::ldexp(1.0, 8 * size);  // two's complement
  }
  const double value = raw * field.scale;
  if (!std::isfinite(value)) {
    return std::nullopt;
  }
  return value;
}

bool encode(Data & data, const Field & field, double value)
{
  double raw = value / field.scale;
  if (!inside(field, 8) || !std::isfinite(value) || !std::isfinite(raw)) {
    return false;
  }
  const int size = size_of(field.type);
  uint32_t bits;
  if (field.type == Type::kFloat32) {
    if (std::abs(raw) > std::numeric_limits<float>::max()) {
      return false;
    }
    const float number = static_cast<float>(raw);
    std::memcpy(&bits, &number, sizeof bits);
  } else if (field.mask != 0xFFFFFFFF) {
    raw = std::round(raw);
    const int shift = shift_of(field.mask);
    if (raw < 0.0 || raw > static_cast<double>(field.mask >> shift)) {
      return false;
    }
    uint32_t whole = 0;
    for (int i = 0; i < size; ++i) {
      whole |= static_cast<uint32_t>(data[field.offset + i]) << (8 * i);
    }
    bits = (whole & ~field.mask) | ((static_cast<uint32_t>(raw) << shift) & field.mask);
  } else {
    raw = std::round(raw);
    const double span = std::ldexp(1.0, 8 * size);
    const double low = is_signed(field.type) ? -span / 2 : 0.0;
    if (raw < low || raw >= low + span) {
      return false;
    }
    bits = static_cast<uint32_t>(static_cast<int64_t>(raw));
  }
  for (int i = 0; i < size; ++i) {
    data[field.offset + i] = static_cast<uint8_t>(bits >> (8 * i));
  }
  return true;
}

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

std::optional<Values> reading(const Message & message, const Data & data, int length, int32_t max)
{
  const auto values = read(message, data, length);
  if (!values) {
    return std::nullopt;
  }
  for (std::size_t i = 0; i < message.fields.size(); ++i) {
    if ((*values)[i] < 0 || (*values)[i] > max) {
      return std::nullopt;
    }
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

}  // namespace rover_can_bus::codec
