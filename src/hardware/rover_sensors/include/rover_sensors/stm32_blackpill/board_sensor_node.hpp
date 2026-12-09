// The sensor node of the STM32 Blackpill boards: one class for every board class, with the
// difference in decoders. The class comes from parameter class, written by rover_configs from
// configs/can/nodes.yaml; frame layouts, scales, ids and bus values come from the same files.
// The wheel, wrist, base and gripper plugins are this node under the names of their files.
#pragma once

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_sensors/shared/board_reader.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/arm/base_decoder.hpp"
#include "rover_sensors/stm32_blackpill/arm/gripper_decoder.hpp"
#include "rover_sensors/stm32_blackpill/arm/wrist_decoder.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_decoder.hpp"

namespace rover_sensors
{

// Node `name` reading the boards of the class in parameter class (wheel, wrist, base or gripper):
// each frame of a board goes to the decoder of the class, which publishes the readings. Sends
// nothing to a bus, and a fault in one board's frames disables that board only.
//
// Example: the node of the wrist, as wrist_sensor_node.cpp registers it:
//   rclcpp::NodeOptions options;
//   BoardSensorNode node("wrist_sensor", options);      // with class: wrist in its parameter file
class BoardSensorNode : public rclcpp::Node
{
public:
  BoardSensorNode(const std::string & name, const rclcpp::NodeOptions & options)
  : rclcpp::Node(name, options)
  {
    decoder_ = make_decoder(RequiredParams(*this, "").value<std::string>("class"), *this);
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
    throw std::invalid_argument(
            "parameter class is " + board_class + ": the classes read here are wheel, wrist, base "
            "and gripper");
  }

  std::unique_ptr<BoardDecoder> decoder_;  // before reader_: the reader's callbacks use it
  std::unique_ptr<BoardReader> reader_;
};

}  // namespace rover_sensors
