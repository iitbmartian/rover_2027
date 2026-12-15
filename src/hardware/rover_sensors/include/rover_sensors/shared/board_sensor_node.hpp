// The sensor node of one CAN board: one class for every board class, with the difference in
// decoders. The ODrives (odrive) are read here; the STM32 Blackpill boards are read by the board
// nodes of rover_can_boards. The board comes from parameter device and its class from parameter
// class, both written by rover_configs from configs/can/boards.yaml; frame layouts, scales, ids and
// bus values come from the same files. Plugin rover_sensors::BoardSensorNode
// (src/board_sensor_node.cpp), started once per board as <board>_sensor.
#pragma once

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_sensors/odrive/odrive_decoder.hpp"
#include "rover_sensors/shared/board_decoder.hpp"
#include "rover_sensors/shared/board_reader.hpp"
#include "rover_sensors/shared/frame_params.hpp"

namespace rover_sensors
{

// Node reading the board of parameter device with the decoder of parameter class (odrive): each
// frame goes to the decoder, which publishes the readings. Sends nothing to a bus, and a fault in
// the board's frames stops the reading of that board only.
//
// Example: the node of the shoulder, as the launch starts it:
//   board_sensor_node --ros-args -r __node:=shoulder_sensor --params-file shoulder_sensor.yaml
//   (class: odrive, device: shoulder, node_id: 6 in the file)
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
    if (board_class == "odrive") {
      return std::make_unique<OdriveDecoder>(node);
    }
    throw std::invalid_argument(
            "parameter class is " + board_class + ": the only class read here is odrive");
  }

  std::unique_ptr<BoardDecoder> decoder_;  // before reader_: the reader's callbacks use it
  std::unique_ptr<BoardReader> reader_;
};

}  // namespace rover_sensors
