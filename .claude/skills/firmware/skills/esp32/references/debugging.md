# Debugging

Official: <https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-guides/fatal-errors.html>

## Serial and log level

Monitor at 115200 baud, also the speed of the ROM boot messages. Unreadable text means a baud mismatch.

`log_e`, `log_w`, `log_i`, `log_d`, `log_v` print when the core debug level allows them. Set it with
`--fqbn esp32:esp32:esp32:DebugLevel=debug` or `build_flags = -DCORE_DEBUG_LEVEL=4` (0 none to 5 verbose). It also
turns on the core's own messages, which often name the failing call. `Serial.setDebugOutput(true);` adds low-level
output.

## Reading a panic

```text
Guru Meditation Error: Core  1 panic'ed (LoadProhibited). Exception was unhandled.
...
EXCVADDR: 0x00000004
Backtrace: 0x400d15a1:0x3ffb2260 0x400d1620:0x3ffb2280
```

| Cause | Usual reason |
|---|---|
| `LoadProhibited`, `StoreProhibited` | null or dangling pointer: `EXCVADDR` near 0 means null |
| `InstrFetchProhibited` | call through a bad function pointer |
| `IntegerDivideByZero` | divisor from unchecked data |
| `Stack canary watchpoint triggered (name)` | that task's stack is too small |
| `Interrupt wdt timeout` | long ISR or critical section |
| `Cache disabled but cached memory region accessed` | ISR code or data in flash during a flash write |
| `abort() was called` | failed assert or `ESP_ERROR_CHECK`, uncaught C++ exception, out of memory |
| `CORRUPT HEAP` | buffer overrun or double free |

## Decoding the backtrace

Each pair is `PC:SP`. Decode the PC values against the `.elf` of the **same build** as the board runs.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 --build-path build .
xtensa-esp32-elf-addr2line -pfiaC -e build/<sketch>.ino.elf 0x400d15a1 0x400d1620
```

The tool is in `<Arduino15>/packages/esp32/tools/esp-x32/<version>/bin/` (2.x:
`tools/xtensa-esp32-elf-gcc/<version>/bin/`). In PlatformIO, `monitor_filters = esp32_exception_decoder` decodes
live. The first line in your own source is the place to look.

## Reset reason

```cpp
#include <esp_system.h>

class BootReport {
 public:
  void print(Print &out) const { out.printf("reset reason %d\n", (int)esp_reset_reason()); }
};

BootReport boot;

void setup() {
  Serial.begin(115200);
  boot.print(Serial);
}

void loop() {}
```

| Value | Name `ESP_RST_...` | Meaning |
|---|---|---|
| 1 | `POWERON` | power applied, or EN button |
| 3 | `SW` | `ESP.restart()` |
| 4 | `PANIC` | crash |
| 5, 6, 7 | `INT_WDT`, `TASK_WDT`, `WDT` | a watchdog |
| 8 | `DEEPSLEEP` | woke from deep sleep |
| 9 | `BROWNOUT` | supply sag |

## Heap and stack

```cpp
class HealthReport {
 public:
  explicit HealthReport(Print &out) : out_(out) {}

  void print() {                           // call from the task whose stack is in question
    out_.printf("heap free %u, lowest %u, largest block %u, stack spare %u\n",
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
                (unsigned)uxTaskGetStackHighWaterMark(NULL));
  }

 private:
  Print &out_;
};

HealthReport health(Serial);

void setup() { Serial.begin(115200); }

void loop() {
  health.print();
  delay(5000);
}
```

A lowest value that keeps falling points to a leak. A large free heap with a small largest block is fragmentation:
reuse fixed buffers and limit `String` building. Keep several hundred bytes of stack spare. Large arrays belong in
static storage. For corruption, calls to `heap_caps_check_integrity_all(true)` between suspects narrow the place.

## Symptom, check, fix

| Symptom | Check | Fix |
|---|---|---|
| upload: `Failed to connect` or `No serial data received` | data cable, port, monitor closed | hold BOOT while connecting; free GPIO 0, 2 and 12 |
| port missing | CP210x or CH340 driver | install the driver, change cable |
| boot loop, `flash read err` or `invalid header` | loads on GPIO 12 and other strapping pins | move the load |
| boot loop with a panic | decode the backtrace | fix the first own frame |
| resets when a motor or Wi-Fi starts | `Brownout` message | [storage-power](storage-power.md) |
| `task_wdt` names `IDLE0` | task on core 0 that stays busy | add `vTaskDelay` or a blocking receive |
| `ledcSetup` or `timerAlarmWrite` not declared | 2.x code on core 3.x | new forms in [pins](pins.md) |
| `invalid conversion` at `esp_now_register_..._cb` | old callback signature | [wireless](wireless.md) |
| `Sketch too big` | partition scheme | [project-build](project-build.md) |
| `multiple definition of` | variable defined in a header | `extern` in header, define once |
| analog read fails with Wi-Fi on | ADC2 pin | move to ADC1 |
| input reads randomly | pin 34 to 39 without an external pull | add a resistor |
| I2C device missing | scan, pull-ups, power, address | [buses](buses.md) |
| CAN silent or bus off | transceiver, termination, bit rate, second node | [buses](buses.md) |
| Wi-Fi never connects | 2.4 GHz network, credentials, disconnect reason | [wireless](wireless.md) |
| ESP-NOW send fails | peer added, same channel, MAC | [wireless](wireless.md) |
| works on USB, fails on battery | supply under load, code waiting for a serial host | fix power; run without a host |

## Narrow it down

Reproduce with the actuators unpowered, cut the sketch down to the failing peripheral, and compare with the core's
example for it. Report what was seen in a run and what is inferred from reading.
