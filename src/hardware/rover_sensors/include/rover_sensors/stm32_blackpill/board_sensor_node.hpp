// The sensor node of one CAN board: one class for every board class, with the difference in
// decoders. The STM32 Blackpill boards (wheel, wrist, base, gripper) and the ODrives (odrive) are
// all read here. The board comes from parameter device and its class from parameter class, both
// written by rover_configs from configs/can/nodes.yaml; frame layouts, scales, ids and bus values
// come from the same files. Plugin rover_sensors::BoardSensorNode (src/board_sensor_node.cpp),
// started once per board as <board>_sensor.
#pragma once

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_sensors/odrive/odrive_decoder.hpp"
#include "rover_sensors/shared/board_reader.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/arm/base_decoder.hpp"
#include "rover_sensors/stm32_blackpill/arm/gripper_decoder.hpp"
#include "rover_sensors/stm32_blackpill/arm/wrist_decoder.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_decoder.hpp"

namespace rover_sensors
{

// Node reading the board of parameter device with the decoder of parameter class (wheel, wrist,
// base, gripper or odrive): each frame goes to the decoder, which publishes the readings. Sends
// nothing to a bus, and a fault in the board's frames stops the reading of that board only.
//
// Example: the node of the wrist, as the launch starts it:
//   board_sensor_node --ros-args -r __node:=wrist_sensor --params-file wrist_sensor.yaml
//   (class: wrist, device: wrist, node_id: 9 in the file)
class BoardSensorNode : public rclcpp::Node
{
public:
  explicit BoardSensorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("board_sensor", options)
  {
    const auto board_class = RequiredParams(*this, "").value<std::string>("class");
    decoder_ = make_decoder(board_class, *this);
    // not used to read: the driver puts a board's frames on its own topic. Declared so that the
    // file says which board it is, and a test compares it with the driver's table.
    const RequiredParams required(*this, board_class);
    required.integer("node_id", 0, required.node_id_max());
    reader_ = std::make_unique<BoardReader>(*this, decoder_->boards());
    reader_->status(
      [this](std::size_t board, diagnostic_msgs::msg::DiagnosticStatus & status) {
        decoder_->report(board, status);
      });
    reader_->start(
      decoder_->read_types(),
      [this](std::size_t board, const rover_msgs::msg::CanFrame & frame) {
        return decoder_->decode(board, frame);
      });
  }

private:
  // The decoder of a board class, std::invalid_argument for a class this node does not read.
  static std::unique_ptr<BoardDecoder> make_decoder(
    const std::string & board_class, rclcpp::Node & node)
  {
    if (board_class == "wheel") {
      return std::make_unique<WheelDecoder>(node);
    }
    if (board_class == "wrist") {
      return std::make_unique<WristDecoder>(node);
    }
    if (board_class == "base") {
      return std::make_unique<BaseDecoder>(node);
    }
    if (board_class == "gripper") {
      return std::make_unique<GripperDecoder>(node);
    }
    if (board_class == "odrive") {
      return std::make_unique<OdriveDecoder>(node);
    }
    throw std::invalid_argument(
            "parameter class is " + board_class + ": the classes read here are wheel, wrist, base, "
            "gripper and odrive");
  }

  std::unique_ptr<BoardDecoder> decoder_;  // before reader_: the reader's callbacks use it
  std::unique_ptr<BoardReader> reader_;
};

}  // namespace rover_sensors
