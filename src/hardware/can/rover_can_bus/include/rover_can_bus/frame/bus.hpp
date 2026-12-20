// The CAN bus behind a small interface, so a fake can stand in, and the options to open one on a
// socket. No ROS.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

enum class SendResult {kSent, kBusy, kLost};  // busy: retry soon. lost: reopen the bus

class Bus
{
public:
  virtual ~Bus() = default;

  // Waits up to timeout_ms, then appends what is already waiting, at most max frames, without
  // waiting for more. False when the bus is lost and has to be reopened.
  virtual bool receive(std::vector<Frame> & out, std::size_t max, int timeout_ms) = 0;

  // True when a frame is still waiting to be read. Only for timing, so a bus may always say false.
  virtual bool more_waiting() const {return false;}

  virtual SendResult send(const Frame & frame) = 0;

  virtual uint64_t dropped() const = 0;       // frames the kernel dropped, socket buffer full
  virtual uint64_t error_frames() const = 0;  // CAN error frames seen
  virtual bool bus_off() const = 0;
  // Of the controller, from the error frames: 0 active, 1 warning, 2 passive.
  virtual int error_level() const {return 0;}
  virtual uint64_t other_frames() const {return 0;}  // extended and remote frames, not handed on
};

struct SocketOptions
{
  std::string channel;       // can0, vcan0
  int rx_buffer = 4194304;   // bytes
  std::vector<uint16_t> node_ids;  // only frames of these boards, empty: all
  int id_shift = 5;
};

}  // namespace rover_can_bus
