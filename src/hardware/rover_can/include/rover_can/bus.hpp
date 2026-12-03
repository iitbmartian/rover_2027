// The CAN bus behind a small interface, so a fake can stand in. No ROS.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rover_can/frame.hpp"

namespace rover_can
{

enum class SendResult {kSent, kBusy, kLost};  // busy: retry soon. lost: reopen the bus

class Bus
{
public:
  virtual ~Bus() = default;

  // Waits up to timeout_ms, then appends what is already waiting, at most max frames, without waiting
  // for more. False when the bus is lost and has to be reopened.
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

// nullptr when the interface cannot be opened, why says what failed.
// The kernel receive stamp, or the realtime clock now when the frame came without one (0).
int64_t stamp_or_now(int64_t kernel_ns);

std::unique_ptr<Bus> open_socket_can(const SocketOptions & options, std::string & why);

// Frames the adapter or its driver lost before the socket (rx_over_errors + rx_dropped +
// rx_fifo_errors of /sys/class/net/<channel>/statistics). Zero if not readable.
uint64_t adapter_lost(const std::string & channel);

}  // namespace rover_can
