// The control socket: relay commands in, state out.
#ifndef FIRMWARE__ESP32__BIOBOX__CONTROL_SERVER_HPP_
#define FIRMWARE__ESP32__BIOBOX__CONTROL_SERVER_HPP_

#include <WiFi.h>
#include <lwip/sockets.h>

#include "Arduino.h"

#include "biobox_logic.hpp"
#include "relay_output.hpp"
#include "settings.h"

namespace biobox
{

// The control socket: bytes in go to the Board, its replies go out, its outputs go to the relays.
class ControlServer
{
public:
  ControlServer()
  : server_(CONTROL_PORT), led_(LED_PIN), peltier_(PELTIER_PIN) {}

  // Outputs first, and OFF (both relay channels released).
  void BeginOutputs() {Apply();}

  void BeginSocket() {server_.begin();}

  // One pass of the main loop. Never waits: the timeouts must be checked every pass.
  void Update(uint32_t now_ms)
  {
    Accept();
    Read(now_ms);
    board_.Tick(now_ms);
    Apply();
    Reply();
  }

private:
  void Accept()
  {
    WiFiClient next = server_.accept();
    if (!next) {return;}
    client_.stop();
    client_ = next;
    client_.setNoDelay(true);
    client_.setTimeout(CONTROL_SEND_TIMEOUT_S);
    board_.Connected();
  }

  void Read(uint32_t now_ms)
  {
    if (!client_) {return;}
    uint8_t chunk[CONTROL_READ_CHUNK_BYTES];
    while (client_.available() > 0) {
      const int count = client_.read(chunk, sizeof(chunk));
      if (count <= 0) {break;}
      board_.Receive(chunk, count, now_ms);
    }
    if (board_.out_of_step() || !client_.connected()) {client_.stop();}
  }

  void Apply()
  {
    led_.Set(board_.led());
    peltier_.Set(board_.peltier());
  }

  // Sent without waiting, since waiting here would hold up the timeouts. A reply that does not fit
  // is dropped: the next state replaces it. Half a reply leaves the stream out of step, so then
  // the client is closed. WiFiClient::availableForWrite() is always 0, so it cannot tell the room.
  void Reply()
  {
    uint8_t packet[PACKET_HEADER_BYTES + PACKET_DATA_MAX_BYTES];
    while (true) {
      const size_t length = board_.TakePacket(packet, sizeof(packet));
      if (length == 0) {return;}
      if (!client_ || !client_.connected()) {continue;}
      const int sent = send(client_.fd(), packet, length, MSG_DONTWAIT);
      if (sent > 0 && static_cast<size_t>(sent) < length) {client_.stop();}
    }
  }

  WiFiServer server_;
  WiFiClient client_;
  biobox::Board board_;
  RelayOutput led_;
  RelayOutput peltier_;
};

}  // namespace biobox

#endif  // FIRMWARE__ESP32__BIOBOX__CONTROL_SERVER_HPP_
