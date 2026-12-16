// The feed socket: one JPEG packet per camera frame.
#ifndef FIRMWARE__ESP32__BIOBOX__FEED_SERVER_HPP_
#define FIRMWARE__ESP32__BIOBOX__FEED_SERVER_HPP_

#include <WiFi.h>

#include "Arduino.h"
#include "esp_camera.h"

#include "biobox_logic.hpp"
#include "settings.h"

namespace biobox
{

// Sends one packet per frame to the one client of the feed socket. It runs in its own task, so
// a slow client can hold up the video but never the relay timeouts of loop().
class FeedServer
{
public:
  FeedServer()
  : server_(FEED_PORT), pacer_(FEED_PERIOD_MS) {}

  void Begin()
  {
    server_.begin();
    xTaskCreatePinnedToCore(&FeedServer::TaskEntry, "feed", FEED_STACK_BYTES, this, 1, nullptr,
                            0);
  }

private:
  static void TaskEntry(void * self)
  {
    static_cast<FeedServer *>(self)->Run();
  }

  void Run()
  {
    while (true) {
      Accept();
      uint32_t sequence = 0;
      if (client_ && client_.connected() && pacer_.Take(millis(), &sequence)) {
        SendFrame(sequence);
      } else {
        vTaskDelay(pdMS_TO_TICKS(FEED_IDLE_MS));
      }
    }
  }

  // A new client replaces the old one, so a ROS node that restarts is not locked out by a
  // connection the board has not noticed is dead.
  void Accept()
  {
    WiFiClient next = server_.accept();
    if (!next) {return;}
    client_.stop();
    client_ = next;
    client_.setNoDelay(true);
    client_.setTimeout(FEED_SEND_TIMEOUT_S);
  }

  void SendFrame(uint32_t sequence)
  {
    camera_fb_t * frame = esp_camera_fb_get();
    if (frame == nullptr) {
      Serial.println("Camera capture failed");
      return;
    }
    uint8_t header[FEED_HEADER_BYTES];
    biobox::Wire::EncodeFeedHeader(millis(), sequence, frame->len, header);
    const bool sent = Write(header, sizeof(header)) && Write(frame->buf, frame->len);
    esp_camera_fb_return(frame);
    if (!sent) {client_.stop();}
  }

  bool Write(const uint8_t * data, size_t length)
  {
    return client_.write(data, length) == length;
  }

  WiFiServer server_;
  WiFiClient client_;
  biobox::FeedPacer pacer_;
};

}  // namespace biobox

#endif  // FIRMWARE__ESP32__BIOBOX__FEED_SERVER_HPP_
