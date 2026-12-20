// The OV2640 camera of the AI-Thinker ESP32-CAM.
#ifndef FIRMWARE__ESP32__BIOBOX__CAMERA_HPP_
#define FIRMWARE__ESP32__BIOBOX__CAMERA_HPP_

#include "Arduino.h"
#include "esp_camera.h"

#include "settings.h"

// ---- AI-Thinker ESP32-CAM camera pins
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

namespace biobox
{

// Sizes of the camera library's enum, which the settings header cannot name. A 1600x1200 JPEG
// is large, so the feed sends one per second (FEED_PERIOD_MS), which the board's WiFi carries.
constexpr framesize_t kFrameSizeWithPsram = FRAMESIZE_UXGA;
constexpr framesize_t kFrameSizeNoPsram = FRAMESIZE_VGA;
// The OV2640 module runs at 20 MHz. An OV3660 module did not start at 20 MHz on the bench: set
// 10000000 for it.
constexpr uint32_t kCameraClockHz = 20000000;

class Camera
{
public:
  bool Begin()
  {
    // Zero every field first: fb_location and grab_mode must not hold stack garbage.
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = kCameraClockHz;
    config.pixel_format = PIXFORMAT_JPEG;
    const bool has_psram = psramFound();
    Serial.printf("PSRAM: %s\n", has_psram ? "found" : "NOT found");
    if (has_psram) {
      config.frame_size = kFrameSizeWithPsram;
      config.jpeg_quality = FEED_JPEG_QUALITY;
      config.fb_count = 2;
      config.fb_location = CAMERA_FB_IN_PSRAM;
      config.grab_mode = CAMERA_GRAB_LATEST;  // always the newest frame
    } else {
      config.frame_size = kFrameSizeNoPsram;  // small enough for the internal RAM
      config.jpeg_quality = FEED_JPEG_QUALITY_NO_PSRAM;
      config.fb_count = 1;
      config.fb_location = CAMERA_FB_IN_DRAM;
      config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    }
    const esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
      Serial.printf("Camera init failed with error 0x%x\n", err);
      if (!has_psram) {
        Serial.println("Hint: Tools > PSRAM must be Enabled (board: AI Thinker ESP32-CAM).");
      }
    }
    return err == ESP_OK;
  }
};

}  // namespace biobox

#endif  // FIRMWARE__ESP32__BIOBOX__CAMERA_HPP_
