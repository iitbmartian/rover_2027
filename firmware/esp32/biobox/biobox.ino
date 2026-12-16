// BIOBOX board: AI-Thinker ESP32-CAM, Arduino core (built with esp32 4.0.0).
//   FEED_PORT     TCP, board to ROS: one packet per camera frame, at FEED_PERIOD_MS
//                 [FEED_TYPE, capture_ms u32, sequence u32, jpeg_length u32, jpeg bytes]
//   CONTROL_PORT  TCP, both ways: packets [type, length, data]
//                 relay_command and state_request in, state out
// Outputs: 2-channel relay, IN1 = GPIO 12 (12 V LED), IN2 = GPIO 13 (12 V Peltier).
// All command and safety logic is in biobox_logic.cpp, the other files only talk to the chip.
// Messages and timeouts: docs/INTERFACE.md.
#include "soc/rtc_cntl_reg.h"  // brownout register
#include "soc/soc.h"

#include "camera.hpp"
#include "control_server.hpp"
#include "feed_server.hpp"
#include "settings.h"
#include "wifi_link.hpp"

namespace {

biobox::Camera camera;
biobox::WifiLink wifi;
biobox::FeedServer feed;
biobox::ControlServer control;
bool camera_ready = false;
bool sockets_open = false;
uint32_t last_pass_ms = 0;

}  // namespace

void setup() {
  control.BeginOutputs();  // both relays OFF before anything else

  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // keeps the camera running on weak supplies
  Serial.begin(SERIAL_BAUD);
  camera_ready = camera.Begin();  // without a camera the board still takes commands
  wifi.Begin();
}

void loop() {
  const uint32_t now_ms = millis();
  if (static_cast<uint32_t>(now_ms - last_pass_ms) < TICK_PERIOD_MS) {
    yield();  // no delay(): the loop returns at once and runs again
    return;
  }
  last_pass_ms = now_ms;
  if (wifi.Update(now_ms) && !sockets_open) {
    Serial.print("WiFi connected, IP address: ");
    Serial.println(WiFi.localIP());
    control.BeginSocket();
    if (camera_ready) feed.Begin();
    sockets_open = true;
  }
  if (sockets_open) control.Update(now_ms);
}
