# Storage and power

Official: <https://docs.espressif.com/projects/arduino-esp32/en/latest/api/preferences.html> and
<https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/sleep_modes.html>

## Which storage

| Data | Use |
|---|---|
| settings, calibration, counters | `Preferences` (NVS) |
| files: logs, web pages, tables | `LittleFS` |
| survives deep sleep only | `RTC_DATA_ATTR` variable |

Flash wears out, and writes stall code that runs from flash. Write on change, at a low rate.

## Preferences

```cpp
#include <Preferences.h>

class CalibrationStore {
 public:
  float offset() {
    Preferences p;
    if (!p.begin("calib", false)) return 0.0f;
    float value = p.getFloat("offset", 0.0f);
    p.end();
    return value;
  }

  uint32_t countBoot() {
    Preferences p;
    if (!p.begin("calib", false)) return 0;      // namespace and keys: 15 characters at most
    uint32_t boots = p.getUInt("boots", 0) + 1;
    p.putUInt("boots", boots);
    p.end();
    return boots;
  }
};

CalibrationStore store;

void setup() {
  Serial.begin(115200);
  Serial.printf("boot %lu offset %.3f\n", (unsigned long)store.countBoot(), store.offset());
}

void loop() {}
```

Read each key with the type it was written as. Structs go through `putBytes` and `getBytes`: store a version number
and check `getBytesLength`. A normal upload keeps NVS. `esptool erase-flash` clears it.

## LittleFS

```cpp
#include <LittleFS.h>

class EventLog {
 public:
  explicit EventLog(const char *path) : path_(path) {}

  bool begin() { return LittleFS.begin(true); }   // true: format when mounting fails, erasing all files
  bool append(uint32_t value) {
    File f = LittleFS.open(path_, FILE_APPEND);
    if (!f) return false;
    f.println(value);
    f.close();
    return true;
  }
  void dump(Print &out) {
    File f = LittleFS.open(path_, FILE_READ);
    while (f && f.available()) out.write(f.read());
    if (f) f.close();
  }

 private:
  const char *const path_;
};

EventLog eventLog("/log.txt");

void setup() {
  Serial.begin(115200);
  if (!eventLog.begin()) {
    Serial.println("LittleFS mount failed");
    return;
  }
  eventLog.append(millis());
  eventLog.dump(Serial);
  Serial.printf("%u of %u bytes used\n", (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes());
}

void loop() {}
```

Paths start with `/`. Upload a `data/` folder with `pio run -t uploadfs`, which replaces the whole file system.
SPIFFS is the older alternative. An SD card uses `SD.h` (SPI).

## Sleep

| Mode | Program | Wakes by |
|---|---|---|
| modem sleep | runs, radio naps | automatic with Wi-Fi |
| light sleep | pauses, then continues | timer, GPIO, touch, UART |
| deep sleep | restarts from `setup()` | timer, RTC pins, touch, ULP |

```cpp
RTC_DATA_ATTR int wakes = 0;                   // RTC memory holds plain static data

class SleepCycle {
 public:
  SleepCycle(uint32_t seconds, gpio_num_t wakePin) : seconds_(seconds), wakePin_(wakePin) {}

  void sleep() {
    esp_sleep_enable_timer_wakeup(seconds_ * 1000000ULL);   // microseconds
    esp_sleep_enable_ext0_wakeup(wakePin_, 0);              // wake on low; external pull-up
    Serial.flush();
    esp_deep_sleep_start();
  }

 private:
  const uint32_t seconds_;
  const gpio_num_t wakePin_;
};

SleepCycle cycle(10, GPIO_NUM_33);

void setup() {
  Serial.begin(115200);
  Serial.printf("wake %d cause %d\n", ++wakes, (int)esp_sleep_get_wakeup_cause());
  cycle.sleep();
}

void loop() {}
```

- RTC pins for wake: 0, 2, 4, 12 to 15, 25 to 27, 32 to 39.
- Outputs float in deep sleep unless held. Give actuator enables an external resistor.
- Close files and stop actuators before sleeping.
- A DevKit's regulator, USB chip and LED draw milliamps, far above the chip's microamps.

## Brownout

The detector resets the chip when its supply sags. Serial shows `Brownout detector was triggered`.

**Warning: motors or servos on the logic supply pull its voltage down and inject spikes.** The board resets during
motion and its outputs float. Give actuators their own supply with a common ground.

Fix the supply:

1. Power the board from a source that delivers at least 500 mA, over a short, thick cable.
2. Add capacitance near the module's 3.3 V pin (for example 470 uF with 100 nF).
3. Separate actuator power, and fit flyback diodes on relays and on motors whose driver lacks them.
4. Have a person measure 3.3 V with an oscilloscope while the load switches.

Keep the detector enabled: disabling it leaves the chip running on bad voltage and can corrupt flash.
