// The WiFi join with the board's static IP.
#ifndef FIRMWARE__ESP32__BIOBOX__WIFI_LINK_HPP_
#define FIRMWARE__ESP32__BIOBOX__WIFI_LINK_HPP_

#include <WiFi.h>

#include "Arduino.h"

#include "settings.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
// A build without secrets.h (CI) compiles, and a board flashed so joins no network.
#warning \
  "secrets.h is missing: using secrets.example.h. Copy it and enter the WiFi name and password."
#include "secrets.example.h"
#endif

namespace biobox
{

// Joins the WiFi with the static IP, and joins again when the link drops.
class WifiLink
{
public:
  WifiLink()
  : address_(NET_PREFIX_1, NET_PREFIX_2, NET_PREFIX_3, NET_HOST_BASE + BOX_ID),
    gateway_(NET_PREFIX_1, NET_PREFIX_2, NET_PREFIX_3, NET_GATEWAY_4),
    mask_(NET_SUBNET_MASK_1, NET_SUBNET_MASK_2, NET_SUBNET_MASK_3, NET_SUBNET_MASK_4) {}

  void Begin()
  {
    Serial.printf("Connecting to %s as box %d\n", WIFI_SSID, BOX_ID);
    WiFi.mode(WIFI_STA);
    if (!WiFi.config(address_, gateway_, mask_)) {  // must come before WiFi.begin()
      Serial.println("Static IP configuration failed");
    }
    WiFi.setSleep(false);  // lower video latency
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    tried_ms_ = millis();
  }

  // True while the link is up. Starts a new try every WIFI_RETRY_MS while it is not.
  bool Update(uint32_t now_ms)
  {
    if (WiFi.status() == WL_CONNECTED) {return true;}
    if (static_cast<uint32_t>(now_ms - tried_ms_) >= WIFI_RETRY_MS) {
      tried_ms_ = now_ms;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    return false;
  }

private:
  const IPAddress address_;
  const IPAddress gateway_;
  const IPAddress mask_;
  uint32_t tried_ms_ = 0;
};

}  // namespace biobox

#endif  // FIRMWARE__ESP32__BIOBOX__WIFI_LINK_HPP_
