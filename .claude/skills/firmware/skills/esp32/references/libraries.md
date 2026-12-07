# Libraries for sensors, servos and motors

Registry: <https://docs.arduino.cc/libraries/>. Versions below are from the Arduino index in December 2026. Keep a
project's existing pin, and install new libraries before going offline.

## Motion

| Job | Library (version) | Use when |
|---|---|---|
| a few hobby servos | `ESP32Servo` (6.0.0) | servo signal direct from GPIO |
| many servos | `Adafruit PWM Servo Driver Library` (3.0.3) | PCA9685 board over I2C |
| DC motor with H-bridge | core LEDC ([pins](pins.md)) | PWM and direction pins |
| stepper, simple moves | `AccelStepper` (1.64.0) | low step rate, `run()` called constantly |
| stepper, fast or several | `FastAccelStepper` (2.0.2) | hardware-timed steps, loop stays free |
| Trinamic driver settings | `TMCStepper` (0.7.3) | current and microsteps over UART or SPI |
| brushless FOC | `Simple FOC` (2.4.0) | torque or position control with a sensor |
| quadrature encoder | `ESP32Encoder` (6.0.0) | counts in the pulse counter hardware |

## Sensors and inputs

| Job | Library (version) | Use when |
|---|---|---|
| buttons, switches | `Bounce2` (2.71.0) | debouncing |
| IMU with fusion | `Adafruit BNO055` (1.6.4) | orientation computed on the sensor |
| IMU raw | `Adafruit MPU6050` (2.2.9) | accel and gyro, own filter |
| temperature, pressure, humidity | `Adafruit BME280 Library` (2.3.0) | air measurements |
| temperature probe | `OneWire` (2.3.8) with `DallasTemperature` (4.0.6) | DS18B20 |
| current and bus voltage | `Adafruit INA219` (1.2.3) | supply monitoring |
| distance | `VL53L0X` (1.3.1, Pololu) | time of flight, about 1 m |
| load cell | `HX711` (0.6.6) | weighing amplifier |
| GPS NMEA | `TinyGPSPlus` (1.0.3) | any serial receiver |
| u-blox settings, RTK | `SparkFun u-blox GNSS v3` (3.1.15) | UBX protocol |

## Messages and network

| Job | Library (version) | Use when |
|---|---|---|
| JSON | `ArduinoJson` (7.4.3) | structured messages |
| web socket | `WebSockets` (2.7.2) | client or server polled from `loop()` |
| async web server | `ESP Async WebServer` (3.12.1) with `Async TCP` (3.6.1) | pages and sockets from callbacks |

## Before adding one

- Read its `examples/` folder: it matches the installed version and is available offline.
- Build it on the project's core. Old ESP32 libraries fail on `ledcSetup`, `timerAlarmWrite` or old ESP-NOW
  callbacks ([debugging](debugging.md)).
- Look for waiting calls: `DallasTemperature` blocks during conversion unless `setWaitForConversion(false)`, and
  `pulseIn` blocks up to its timeout.

## Servo

```cpp
#include <ESP32Servo.h>

struct ServoConfig {
  int pin;
  int minUs, maxUs;   // from the servo datasheet
  int safeUs;
};

class Gripper {
 public:
  explicit Gripper(const ServoConfig &config) : config_(config) {}

  void begin() {
    servo_.setPeriodHertz(50);
    servo_.attach(config_.pin, config_.minUs, config_.maxUs);
    moveTo(config_.safeUs);
  }
  void moveTo(int us) { servo_.writeMicroseconds(constrain(us, config_.minUs, config_.maxUs)); }

 private:
  const ServoConfig config_;
  Servo servo_;
};

Gripper gripper({13, 500, 2400, 1500});

void setup() { gripper.begin(); }
void loop() {}
```

**Warning: a servo jumps to the first pulse it receives.** The mechanism can pinch fingers or hit its end stop.
Write a known safe position, and have a person test first with the horn detached.

A pulse range wider than the servo's travel stalls it against its stop and overheats it.

## DC motor with PWM and direction

```cpp
class DcMotor {
 public:
  DcMotor(int pwmPin, int dirPin) : pwmPin_(pwmPin), dirPin_(dirPin) {}

  bool begin() {
    pinMode(dirPin_, OUTPUT);
    if (!ledcAttach(pwmPin_, 20000, 10)) return false;
    drive(0.0f);
    return true;
  }
  void drive(float u) {                    // -1 to 1; a value that is not finite stops
    u = isfinite(u) ? constrain(u, -1.0f, 1.0f) : 0.0f;
    digitalWrite(dirPin_, u >= 0);
    ledcWrite(pwmPin_, (uint32_t)(fabsf(u) * 1023));
  }

 private:
  const int pwmPin_, dirPin_;
};

DcMotor motor(25, 26);

void setup() { motor.begin(); }
void loop() {}
```

Match the frequency and the input mode (PWM and DIR, or IN1 and IN2) to the driver datasheet. RC-style motor
controllers take servo pulses instead.

## JSON

```cpp
#include <ArduinoJson.h>

struct Command {
  float speed;
};

class CommandParser {
 public:
  bool parse(const char *text, Command &out) const {
    JsonDocument doc;                      // version 7
    if (deserializeJson(doc, text) || !doc["speed"].is<float>()) return false;
    out.speed = doc["speed"];
    return true;
  }
};

CommandParser parser;

void setup() {
  Serial.begin(115200);
  Command command;
  if (parser.parse("{\"speed\":0.5}", command)) Serial.println(command.speed);
}

void loop() {}
```
