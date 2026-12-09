// What differs between the board classes of the STM32 Blackpill boards: how a frame of the board
// becomes readings. BoardSensorNode picks one decoder by the board class that nodes.yaml gives the
// board. A new class adds a decoder, a branch in make_decoder of board_sensor_node.hpp, an entry
// file src/stm32_blackpill/<class>_sensor_node.cpp, a row in KINDS of rover_configs
// board_nodes.py and a builder in rover_configs node_parameters.py.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_sensors
{

// Reads the frames of the boards of one class and publishes their readings.
//
// Example: a decoder of the wrist class, as BoardSensorNode drives it:
//   WristDecoder decoder(*this);                          // declares its parameters and topics
//   BoardReader reader(*this, decoder.boards());
//   reader.start(decoder.read_types(), [&](std::size_t board, const CanFrame & frame) {
//     return decoder.decode(board, frame);
//   });
class BoardDecoder
{
public:
  virtual ~BoardDecoder() = default;

  // The boards it reads: the board number of decode() is the index here.
  virtual const std::vector<std::string> & boards() const = 0;

  // The types of the frames it reads, all different.
  virtual std::vector<uint8_t> read_types() const = 0;

  // A frame of one board: nullopt for a type it does not read, else whether it could be used.
  virtual std::optional<bool> decode(
    std::size_t board, const rover_msgs::msg::CanFrame & frame) = 0;

  // More values, or a worse level, for the diagnostics status of a board.
  virtual void report(std::size_t, diagnostic_msgs::msg::DiagnosticStatus &) const {}
};

// A decoder of a class with one board, named by parameter device.
class OneBoardDecoder : public BoardDecoder
{
public:
  const std::vector<std::string> & boards() const override {return boards_;}

protected:
  explicit OneBoardDecoder(rclcpp::Node & node)
  : boards_{rover_can::codec::device_param(node)} {}

private:
  std::vector<std::string> boards_;
};

}  // namespace rover_sensors
