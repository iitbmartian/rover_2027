# Buses: UART, I2C, SPI, CAN

Official: <https://docs.espressif.com/projects/arduino-esp32/en/latest/libraries.html> (APIs: serial, i2c, spi) and
<https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/twai.html>

Connect the grounds of all devices on a bus.

## UART

Three ports: `Serial` (USB bridge, GPIO 1/3), `Serial1`, `Serial2`. Give the pins explicitly: core 3.x moved the
defaults of `Serial1` and `Serial2`.

```cpp
class LineReader {
 public:
  explicit LineReader(Stream &port) : port_(port) {}

  const char *poll() {                          // a full line, or nullptr, without waiting
    while (port_.available()) {
      char c = port_.read();
      if (c == '\n') {
        line_[used_] = '\0';
        used_ = 0;
        return line_;
      }
      if (used_ < sizeof(line_) - 1) line_[used_++] = c;
      else used_ = 0;                           // overlong line: drop it
    }
    return nullptr;
  }

 private:
  Stream &port_;
  char line_[64];
  size_t used_ = 0;
};

LineReader reader(Serial2);

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);                  // before begin
  Serial2.begin(115200, SERIAL_8N1, 16, 17);      // RX, TX
}

void loop() {
  if (const char *line = reader.poll()) Serial.println(line);
}
```

`readStringUntil()` and `parseInt()` wait up to the stream timeout (1 s by default). TX goes to the other side's
RX. RS-232 and RS-485 need a transceiver chip.

## I2C

Default pins: SDA 21, SCL 22. The bus needs pull-ups to 3.3 V (about 4.7 kohm), often present on breakout boards.

```cpp
#include <Wire.h>

class I2cDevice {
 public:
  I2cDevice(TwoWire &bus, uint8_t address) : bus_(bus), address_(address) {}

  bool present() {
    bus_.beginTransmission(address_);
    return bus_.endTransmission() == 0;
  }
  bool read(uint8_t reg, uint8_t *out, size_t n) {
    bus_.beginTransmission(address_);
    bus_.write(reg);
    if (bus_.endTransmission(false) != 0) return false;   // repeated start
    if (bus_.requestFrom(address_, n) != n) return false;
    for (size_t i = 0; i < n; i++) out[i] = bus_.read();
    return true;
  }

 private:
  TwoWire &bus_;
  const uint8_t address_;
};

I2cDevice imu(Wire, 0x68);

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22, 400000);
  Wire.setTimeOut(20);                                    // ms
  for (uint8_t a = 1; a < 127; a++) {                     // scan
    if (I2cDevice(Wire, a).present()) Serial.printf("device at 0x%02X\n", a);
  }
}

void loop() {
  uint8_t id;
  if (imu.read(0x75, &id, 1)) Serial.println(id, HEX);
  delay(500);
}
```

- Datasheets may give an 8-bit address. `Wire` takes the 7-bit one (shift right by one).
- `endTransmission()`: 0 ok, 2 address NACK (wiring, address, power), 5 timeout (stuck line, missing pull-up).
- A device holding SDA low after a reset is freed by power cycling it, or by clocking SCL nine times as GPIO.
- Long wires and motor noise: lower the clock to 100 kHz, shorten and twist the wires.
- Libraries that call `Wire.begin()` themselves: call `Wire.setPins(sda, scl)` first.

## SPI

VSPI pins (the `SPI` object): SCK 18, MISO 19, MOSI 23, SS 5. One chip select per device.

```cpp
#include <SPI.h>

class SpiDevice {
 public:
  SpiDevice(SPIClass &bus, int csPin, const SPISettings &settings)
      : bus_(bus), csPin_(csPin), settings_(settings) {}

  void begin() {
    pinMode(csPin_, OUTPUT);
    digitalWrite(csPin_, HIGH);
  }
  uint8_t query(uint8_t command) {
    bus_.beginTransaction(settings_);
    digitalWrite(csPin_, LOW);
    bus_.transfer(command);
    uint8_t value = bus_.transfer(0x00);
    digitalWrite(csPin_, HIGH);
    bus_.endTransaction();
    return value;
  }

 private:
  SPIClass &bus_;
  const int csPin_;
  const SPISettings settings_;                 // from the device datasheet
};

SpiDevice flash(SPI, 5, SPISettings(1000000, MSBFIRST, SPI_MODE0));

void setup() {
  SPI.begin(18, 19, 23, -1);                   // the class drives chip select
  flash.begin();
}

void loop() {
  flash.query(0x9F);
  delay(100);
}
```

A second bus: `SPIClass hspi(HSPI); hspi.begin(14, 12, 13, 15);`. GPIO 12 is a strapping pin
([pins](pins.md)), so remap MISO when the device pulls it high at reset.

## CAN (TWAI)

The chip has a CAN 2.0 controller and **needs an external transceiver** (3.3 V logic, such as SN65HVD230) between
its TX/RX pins and CANH/CANL. A bus has 120 ohm at each of its two ends: about 60 ohm measured unpowered across
CANH and CANL. The classic ESP32 controller handles classic CAN only, and CAN FD frames cause errors on it.
Ids and layouts: [firmware:can-protocol](../../can-protocol/SKILL.md).

```cpp
#include "driver/twai.h"

class CanBus {
 public:
  CanBus(gpio_num_t tx, gpio_num_t rx) : tx_(tx), rx_(rx) {}

  bool begin() {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(tx_, rx_, TWAI_MODE_NORMAL);
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  }
  bool receive(twai_message_t &out) { return twai_receive(&out, 0) == ESP_OK; }
  bool send(uint32_t id, const uint8_t *data, uint8_t length) {   // 11-bit id
    if (length > 8) return false;
    twai_message_t m = {};                     // m.extd = 1 for a 29-bit id
    m.identifier = id;
    m.data_length_code = length;
    memcpy(m.data, data, length);
    return twai_transmit(&m, 0) == ESP_OK;
  }
  void recover() {                             // call periodically
    twai_status_info_t s;
    if (twai_get_status_info(&s) != ESP_OK) return;
    if (s.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
    else if (s.state == TWAI_STATE_STOPPED) twai_start();   // after recovery
  }

 private:
  const gpio_num_t tx_, rx_;
};

CanBus can(GPIO_NUM_32, GPIO_NUM_33);

void setup() {
  Serial.begin(115200);
  if (!can.begin()) Serial.println("CAN start failed");
}

void loop() {
  twai_message_t m;
  while (can.receive(m)) {
    if (!m.rtr) Serial.printf("id 0x%lX len %u\n", (unsigned long)m.identifier, m.data_length_code);
  }
  static uint32_t last = 0;
  if (millis() - last >= 100) {
    last = millis();
    const uint8_t data[2] = {0x01, 0x02};
    can.send(0x123, data, sizeof(data));
    can.recover();
  }
}
```

- A frame needs another node to acknowledge it. A lone board counts transmit errors and goes error passive.
- `TWAI_MODE_NO_ACK` with `tx.self = 1` tests one board with its transceiver.
- `driver/twai.h` is the legacy driver in ESP-IDF 5.5 and still builds. Its successor is `esp_twai_onchip.h`.
