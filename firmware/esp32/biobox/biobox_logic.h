// Packet, command and safety logic of the BIOBOX board.
// Plain C++: no Arduino or ESP calls, and time comes in as an argument, so the
// same code runs on a PC (see src/tests/ros2/firmware/biobox).
#ifndef FIRMWARE_ESP32_BIOBOX_BIOBOX_LOGIC_H_
#define FIRMWARE_ESP32_BIOBOX_BIOBOX_LOGIC_H_

#include <stddef.h>
#include <stdint.h>

#include "settings.h"

namespace biobox {

// What the controller asks of the two outputs. Each value must be 0 or 1.
struct RelayCommand {
  uint8_t led;
  uint8_t peltier;
};

// The byte layouts of the messages (the ROS side: configs/bio/biobox.yaml).
class Wire {
 public:
  // False when `length` is not the message's length. The values are not judged
  // here: the Controller refuses anything but 0 and 1.
  static bool DecodeRelayCommand(const uint8_t* data, size_t length, RelayCommand* command);
  static bool DecodeStateRequest(const uint8_t* data, size_t length, uint8_t* token);
  // Writes the data bytes of a state message and returns their number.
  static size_t EncodeState(uint8_t token, uint8_t led, uint8_t peltier, uint8_t* out);
  // Writes the FEED_HEADER_BYTES before the JPEG bytes of one frame.
  static size_t EncodeFeedHeader(uint32_t capture_ms, uint32_t sequence, uint32_t jpeg_length,
                                 uint8_t* out);
};

// The two outputs and their command timeouts. Both start OFF.
class Controller {
 public:
  // A timeout of 0 means that output never times out.
  Controller(uint32_t led_timeout_ms, uint32_t peltier_timeout_ms);

  // Applies a command. A value other than 0 or 1 changes nothing and returns
  // false. An "on" restarts that output's timeout.
  bool Apply(const RelayCommand& command, uint32_t now_ms);

  // Call often. Switches off every output whose timeout has run out.
  // Returns true if an output changed.
  bool Tick(uint32_t now_ms);

  bool led() const { return led_; }
  bool peltier() const { return peltier_; }

 private:
  bool led_ = false;
  bool peltier_ = false;
  uint32_t led_timeout_ms_;
  uint32_t peltier_timeout_ms_;
  uint32_t led_refreshed_ms_ = 0;
  uint32_t peltier_refreshed_ms_ = 0;
};

// Cuts packets [type, length, data] out of the bytes of a TCP stream.
class PacketReader {
 public:
  enum class Status {
    kNone,    // no whole packet yet
    kPacket,  // one packet was returned
    kBad,     // a length no message has: the stream is out of step
  };

  // Keeps as many of the bytes as fit and returns how many it took. Call Next()
  // until it says kNone, then push the rest.
  size_t Push(const uint8_t* data, size_t length);
  Status Next(uint8_t* type, uint8_t* data, size_t* length);
  // Forgets everything held, for a new client.
  void Reset();

 private:
  uint8_t buffer_[PACKET_BUFFER_BYTES] = {};
  size_t held_ = 0;
};

// Says when the next camera frame is due: every FEED_PERIOD_MS, never in a burst
// after a slow frame.
class FeedPacer {
 public:
  explicit FeedPacer(uint32_t period_ms) : period_ms_(period_ms) {}

  // True when a frame is due. Then it counts the frame: `sequence` is its number,
  // from 0.
  bool Take(uint32_t now_ms, uint32_t* sequence);

 private:
  uint32_t period_ms_;
  uint32_t last_ms_ = 0;
  uint32_t sequence_ = 0;
  bool started_ = false;
};

// Everything the board decides, for the bytes of the control socket.
class Board {
 public:
  Board();

  // Bytes read from the control socket.
  void Receive(const uint8_t* data, size_t length, uint32_t now_ms);
  // The main loop. Returns true if an output changed.
  bool Tick(uint32_t now_ms);
  // A client has just connected: it gets the state, and half a packet of an
  // earlier client is forgotten.
  void Connected();
  // Copies the next reply packet, header included, and returns its length, or 0
  // when none is waiting. `capacity` must be at least PACKET_HEADER_BYTES +
  // PACKET_DATA_MAX_BYTES.
  size_t TakePacket(uint8_t* out, size_t capacity);
  // True once the stream had a length no message has: the caller closes the
  // socket and Connected() clears it.
  bool out_of_step() const { return out_of_step_; }

  bool led() const { return controller_.led(); }
  bool peltier() const { return controller_.peltier(); }

 private:
  struct Reply {
    uint8_t token;
    bool led;
    bool peltier;
  };

  void Handle(uint8_t type, const uint8_t* data, size_t length, uint32_t now_ms);
  void QueueState(uint8_t token);

  Controller controller_;
  PacketReader reader_;
  Reply replies_[REPLY_QUEUE_PACKETS] = {};
  size_t first_reply_ = 0;
  size_t reply_count_ = 0;
  bool out_of_step_ = false;
};

}  // namespace biobox

#endif  // FIRMWARE_ESP32_BIOBOX_BIOBOX_LOGIC_H_
