# Pins and basics (classic ESP32)

Official: <https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/gpio.html> and the
module datasheet. Arduino API: <https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html>

**Warning: ESP32 pins take 3.3 V at most.** A 5 V signal can destroy the pin or the chip. Use a level shifter or
divider, and let a pin drive a transistor or driver for any load above a few milliamps.

## Pin map

| GPIO | Limit |
|---|---|
| 6 to 11 | wired to the module's flash: leave unused |
| 16, 17 | taken by PSRAM on WROVER modules, free on WROOM |
| 34, 35, 36, 39 | input only, no internal pull resistors |
| 1, 3 | UART0: upload and serial monitor |
| 0, 2, 5, 12, 15 | strapping pins, read at reset |
| 25, 26 | DAC outputs |
| usually safe | 4, 13, 14, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33 |

| Strapping pin | Effect of its level at reset |
|---|---|
| 0 | low enters the download mode |
| 2 | must be low or floating to enter the download mode |
| 12 | high selects 1.8 V flash: a 3.3 V module then fails to boot |
| 15 | low silences the ROM boot messages |
| 5 | with 15, sets SDIO slave timing |

Some pins (1, 3, 5, 14, 15 among them) pulse or drive during boot. Put motor and relay enables on a quiet pin with
an external resistor holding the off level, since pins float during reset and upload.

## Digital input and output

```cpp
class ButtonLamp {
 public:
  ButtonLamp(int ledPin, int buttonPin) : ledPin_(ledPin), buttonPin_(buttonPin) {}

  void begin() {                              // hardware calls go here, after boot
    pinMode(ledPin_, OUTPUT);
    digitalWrite(ledPin_, LOW);
    pinMode(buttonPin_, INPUT_PULLUP);        // also INPUT, INPUT_PULLDOWN, OUTPUT_OPEN_DRAIN
  }
  void update() { digitalWrite(ledPin_, digitalRead(buttonPin_) == LOW); }

 private:
  const int ledPin_, buttonPin_;
};

ButtonLamp lamp(2, 27);

void setup() { lamp.begin(); }
void loop() { lamp.update(); }
```

## Pin interrupts

```cpp
class PulseCounter {
 public:
  explicit PulseCounter(int pin) : pin_(pin) {}

  void begin() {
    pinMode(pin_, INPUT_PULLUP);
    attachInterruptArg(pin_, isr, this, FALLING);   // RISING, CHANGE, ONLOW, ONHIGH
  }
  uint32_t take() {                                 // count since the last call
    noInterrupts();
    uint32_t n = pulses_;
    pulses_ = 0;
    interrupts();
    return n;
  }

 private:
  static void ARDUINO_ISR_ATTR isr(void *self) {
    auto *c = static_cast<PulseCounter *>(self);
    c->pulses_ = c->pulses_ + 1;
  }
  const int pin_;
  volatile uint32_t pulses_ = 0;
};

PulseCounter counter(27);

void setup() {
  Serial.begin(115200);
  counter.begin();
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.println(counter.take());
  }
}
```

ISR rules are in [concurrency](concurrency.md). Count fast encoders with the pulse counter hardware
([libraries](libraries.md)).

## ADC

| Unit | Pins | With Wi-Fi on |
|---|---|---|
| ADC1 | 32, 33, 34, 35, 36, 39 | works |
| ADC2 | 0, 2, 4, 12, 13, 14, 15, 25, 26, 27 | reads fail: use ADC1 |

- 12 bit (0 to 4095). Readings are noisy and non-linear, worst near the ends of the range.
- `analogReadMilliVolts()` applies the factory calibration. Average several samples.
- Attenuation sets the range: about 0.1 to 0.95 V at `ADC_0db`, 0.15 to 2.45 V accurate at `ADC_11db`
  (default), which still reads, less accurately, up to about 3.1 V.
- For accurate measurement, use an external ADC such as the ADS1115.

```cpp
class VoltageSensor {
 public:
  explicit VoltageSensor(int pin) : pin_(pin) {}

  void begin() {
    analogReadResolution(12);
    analogSetPinAttenuation(pin_, ADC_11db);
  }
  uint32_t readMillivolts() {
    uint32_t sum = 0;
    for (int i = 0; i < kSamples; i++) sum += analogReadMilliVolts(pin_);
    return sum / kSamples;
  }

 private:
  static constexpr int kSamples = 16;
  const int pin_;
};

VoltageSensor sensor(34);

void setup() {
  Serial.begin(115200);
  sensor.begin();
}

void loop() {
  Serial.println(sensor.readMillivolts());
  delay(200);
}
```

## DAC and touch

`dacWrite(25, 128);` gives about half of 3.3 V on GPIO 25 or 26, 8 bit, high impedance.

Touch pins: T0=4, T1=0, T2=2, T3=15, T4=13, T5=12, T6=14, T7=27, T8=33, T9=32. `touchRead(pin)` on the classic
ESP32 falls when touched. The scale can differ between core versions, so print the untouched and touched values
and set the threshold between them.

## PWM with LEDC

Core 3.x addresses LEDC by pin and picks the channel itself.

```cpp
struct PwmConfig {
  int pin;
  uint32_t hz;
  uint8_t bits;
};

class PwmOutput {
 public:
  explicit PwmOutput(const PwmConfig &config) : config_(config) {}

  bool begin() {                                   // false on an impossible setting
    if (!ledcAttach(config_.pin, config_.hz, config_.bits)) return false;
    return ledcWrite(config_.pin, 0);
  }
  void setDuty(float fraction) {                   // 0 to 1
    const uint32_t top = (1u << config_.bits) - 1;
    ledcWrite(config_.pin, (uint32_t)(constrain(fraction, 0.0f, 1.0f) * top));
  }

 private:
  const PwmConfig config_;
};

PwmOutput pwm({25, 20000, 10});

void setup() { pwm.begin(); }
void loop() { pwm.setDuty(0.25f); }
```

| Core 3.x | 2.x |
|---|---|
| `ledcAttach(pin, hz, bits)` | `ledcSetup(ch, hz, bits); ledcAttachPin(pin, ch);` |
| `ledcWrite(pin, duty)` | `ledcWrite(ch, duty)` |
| `ledcDetach(pin)` | `ledcDetachPin(pin)` |

`analogWrite(pin, 0..255)` also works. Maximum frequency is about 80 MHz / 2^bits. Channels share timers in pairs.
When outputs need different frequencies, place them on separate pairs with
`ledcAttachChannel(pin, hz, bits, channel)`.

## Hardware timers

```cpp
class PeriodicTick {
 public:
  void begin(uint32_t periodUs) {
    timer_ = timerBegin(1000000);                  // 1 MHz: one count is 1 us
    timerAttachInterruptArg(timer_, &isr, this);
    timerAlarm(timer_, periodUs, true, 0);         // reload, 0 = unlimited
  }
  bool take() {
    if (!tick_) return false;
    tick_ = false;
    return true;
  }

 private:
  static void ARDUINO_ISR_ATTR isr(void *self) { static_cast<PeriodicTick *>(self)->tick_ = true; }
  hw_timer_t *timer_ = nullptr;
  volatile bool tick_ = false;
};

PeriodicTick tick;

void setup() { tick.begin(10000); }

void loop() {
  if (tick.take()) { /* 100 Hz work */ }
}
```

2.x: `timerBegin(0, 80, true)`, `timerAttachInterrupt(timer, &onTimer, true)`, `timerAlarmWrite(timer, 10000, true)`
and `timerAlarmEnable(timer)`. For periodic work at millisecond scale, a task or `millis()` is simpler.
