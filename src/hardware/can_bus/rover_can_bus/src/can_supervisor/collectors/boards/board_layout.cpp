// BoardLayout: field values out of frame bytes, with the mask and then the unknown marker.
#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

std::optional<double> value_of(const Decoded & decoded, const std::string & name)
{
  for (const auto & [field, value] : decoded) {
    if (field == name) {
      return value;
    }
  }
  return std::nullopt;
}

std::optional<double> FieldLayout::read(const std::vector<uint8_t> & data) const
{
  codec::Data bytes{};
  const std::size_t length = std::min(data.size(), bytes.size());
  std::copy(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(length), bytes.begin());
  // the bits of the mask, shifted down, then the marker is compared with that count
  codec::Field counted{offset, type, 1.0, 0xFFFFFFFF};
  if (mask && type != codec::Type::kFloat32) {
    counted.mask = static_cast<uint32_t>(*mask);
  }
  const std::optional<double> raw = codec::decode(bytes, static_cast<int>(length), counted);
  if (!raw || (invalid && *raw == static_cast<double>(*invalid))) {
    return std::nullopt;
  }
  return *raw * scale;
}

const FieldLayout * FrameLayout::field(const std::string & name) const
{
  for (const FieldLayout & found : fields) {
    if (found.name == name) {
      return &found;
    }
  }
  return nullptr;
}

Decoded FrameLayout::decode(const std::vector<uint8_t> & data) const
{
  Decoded decoded;
  for (const FieldLayout & each : fields) {
    decoded.emplace_back(each.name, each.read(data));
  }
  return decoded;
}

const FrameLayout * BoardLayout::frame(const std::string & name) const
{
  for (const FrameLayout & found : frames) {
    if (found.name == name) {
      return &found;
    }
  }
  return nullptr;
}

std::vector<const FrameLayout *> BoardLayout::frames_to(const std::string & direction) const
{
  std::vector<const FrameLayout *> found;
  for (const FrameLayout & each : frames) {
    if (each.direction == direction) {
      found.push_back(&each);
    }
  }
  return found;
}

}  // namespace rover_can_bus::supervisor
