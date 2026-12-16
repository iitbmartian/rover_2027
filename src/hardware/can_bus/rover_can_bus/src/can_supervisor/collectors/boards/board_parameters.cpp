#include "rover_can_bus/can_supervisor/collectors/boards/board_parameters.hpp"

#include <stdexcept>
#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

// The files of configs/can that hold the parameters, named when one is not set.
constexpr char kNodes[] = "nodes.yaml";

std::string class_file(const std::string & class_name)
{
  return "classes/" + class_name + ".yaml";
}

}  // namespace

BoardParameters::BoardParameters(ParameterReader & reader)
: reader_(reader)
{
}

BoardData BoardParameters::read()
{
  BoardData data;
  const auto classes = reader_.required<std::vector<std::string>>(
    "classes", "classes of boards", kNodes);
  for (const std::string & name : classes) {
    data.classes.push_back(read_class(name));
  }
  const auto devices = reader_.required<std::vector<std::string>>(
    "devices", "every board", kNodes);
  for (const std::string & name : devices) {
    const std::string key = "device." + name;
    BoardDevice device;
    device.name = name;
    device.node_id = reader_.required<int64_t>(key + ".node_id", "board on the bus", kNodes);
    device.board_class = reader_.required<std::string>(key + ".class", "one of classes", kNodes);
    data.devices.push_back(device);
    const auto hash = reader_.optional<int64_t>(
      "board_hash." + name, "config_hash the launch gives the board");
    if (hash) {
      data.hashes[name] = *hash;
    }
  }
  return data;
}

BoardLayout BoardParameters::read_class(const std::string & name)
{
  const std::string key = "class." + name;
  const std::string file = class_file(name);
  BoardLayout layout;
  layout.name = name;
  layout.heartbeat = reader_.optional<std::string>(
    key + ".heartbeat", "received frame that shows the board lives").value_or("");
  layout.restarted_bit = reader_.optional<int64_t>(
    key + ".restarted_bit", "bit of the heartbeat state that a reset sets");
  const auto frames = reader_.optional<std::vector<std::string>>(
    key + ".frames", "frames of the class").value_or(std::vector<std::string>());
  for (const std::string & frame : frames) {
    layout.frames.push_back(read_frame(key, file, frame));
  }
  return layout;
}

FrameLayout BoardParameters::read_frame(
  const std::string & class_key, const std::string & file, const std::string & name)
{
  const std::string key = class_key + ".frame." + name;
  FrameLayout frame;
  frame.name = name;
  frame.direction = reader_.required<std::string>(key + ".direction", "rx or tx", file);
  frame.type = reader_.required<int64_t>(key + ".type", "message type", file);
  frame.length = reader_.required<int64_t>(key + ".length", "bytes", file);
  frame.period = reader_.optional<double>(key + ".period", "s between frames").value_or(0.0);
  const auto fields = reader_.optional<std::vector<std::string>>(
    key + ".fields", "fields of the frame").value_or(std::vector<std::string>());
  for (const std::string & field : fields) {
    frame.fields.push_back(read_field(key, file, field));
  }
  return frame;
}

FieldLayout BoardParameters::read_field(
  const std::string & frame_key, const std::string & file, const std::string & name)
{
  const std::string key = frame_key + ".field." + name;
  FieldLayout field;
  field.name = name;
  field.offset = static_cast<int>(
    reader_.required<int64_t>(key + ".offset", "first byte", file));
  const auto type = reader_.required<std::string>(key + ".type", "uint8 to float32", file);
  const auto known = codec::type_from_name(type);
  if (!known) {
    throw std::invalid_argument(key + ".type: '" + type + "' is not a field type");
  }
  field.type = *known;
  field.scale = reader_.required<double>(key + ".scale", "value = raw * scale", file);
  field.unit = reader_.required<std::string>(key + ".unit", "unit of the value", file);
  field.invalid = reader_.optional<int64_t>(key + ".invalid", "raw value that means unknown");
  field.mask = reader_.optional<int64_t>(key + ".mask", "bits of the raw value that count");
  return field;
}

}  // namespace rover_can_bus::supervisor
