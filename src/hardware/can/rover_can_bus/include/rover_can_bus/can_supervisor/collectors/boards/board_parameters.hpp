// BoardParameters: the board classes, the boards and their launch hashes, read from parameters.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_plans.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_bus::supervisor
{

/// What the board collector is planned from.
struct BoardData
{
  std::vector<BoardLayout> classes;
  std::vector<BoardDevice> devices;
  std::map<std::string, int64_t> hashes;  ///< config_hash the launch gives each board, if any
};

/// Reads `classes`, `class.<c>.frame.<f>.field.<n>.<key>`, `devices`, `device.<b>.<key>` and
/// `board_hash.<b>`. Needs rclcpp.
/**
 * A value that is not set throws std::invalid_argument naming the parameter and the file of
 * configs/can that holds it; a field type that codec does not know throws one that starts with
 * the parameter.
 *
 * \code{.cpp}
 * rclcpp::Node node("can_supervisor");
 * rover_can_bus::ParameterReader reader(node);
 * rover_can_bus::supervisor::BoardParameters boards(reader);
 * EXPECT_THROW(boards.read(), std::invalid_argument);  // classes is not set
 * \endcode
 */
class BoardParameters
{
public:
  explicit BoardParameters(ParameterReader & reader);

  BoardData read();

private:
  BoardLayout read_class(const std::string & name);
  FrameLayout read_frame(
    const std::string & class_key, const std::string & file, const std::string & name);
  FieldLayout read_field(
    const std::string & frame_key, const std::string & file, const std::string & name);

  ParameterReader & reader_;
};

}  // namespace rover_can_bus::supervisor
