// The control socket: relay commands in, state out.
#ifndef FIRMWARE_ESP32_BIOBOX_CONTROL_SERVER_H_
#define FIRMWARE_ESP32_BIOBOX_CONTROL_SERVER_H_

#include <WiFi.h>

#include "Arduino.h"

#include "biobox_logic.h"
#include "relay_output.h"
#include "settings.h"

namespace biobox {

// The control socket: bytes in go to the Board, its replies go out, its outputs go to the relays.
class ControlServer {
 public:
  ControlServer() : server_(CONTROL_PORT), led_(LED_PIN), peltier_(PELTIER_PIN) {}

  // Outputs first, and OFF (both relay channels released).
  void BeginOutputs() { Apply(); }

  void BeginSocket() { server_.begin(); }

  // One pass of the main loop. Never waits: the timeouts must be checked every pass.
  void Update(uint32_t now_ms) {
    Accept();
    Read(now_ms);
    board_.Tick(now_ms);
    Apply();
    Reply();
  }

 private:
  void Accept() {
    WiFiClient next = server_.accept();
    if (!next) return;
    client_.stop();
    client_ = next;
    client_.setNoDelay(true);
    client_.setTimeout(CONTROL_SEND_TIMEOUT_S);
    board_.Connected();
  }

  void Read(uint32_t now_ms) {
    if (!client_) return;
    uint8_t chunk[CONTROL_READ_CHUNK_BYTES];
    while (client_.available() > 0) {
      const int count = client_.read(chunk, sizeof(chunk));
      if (count <= 0) break;
      board_.Receive(chunk, count, now_ms);
    }
    if (board_.out_of_step() || !client_.connected()) client_.stop();
  }

  void Apply() {
    led_.Set(board_.led());
    peltier_.Set(board_.peltier());
  }

  // A reply that does not fit the socket's free space is dropped: the next state replaces it,
  // and waiting here would hold up the timeouts.
  void Reply() {
    uint8_t packet[PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES];
    while (true) {
      const size_t length = board_.TakePacket(packet, sizeof(packet));
      if (length == 0) return;
      if (client_ && client_.connected() &&
          static_cast<size_t>(client_.availableForWrite()) >= length) {
        client_.write(packet, length);
      }
    }
  }

  WiFiServer server_;
  WiFiClient client_;
  biobox::Board board_;
  RelayOutput led_;
  RelayOutput peltier_;
};

}  // namespace biobox

#endif  // FIRMWARE_ESP32_BIOBOX_CONTROL_SERVER_H_
