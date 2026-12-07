# Concurrency and timing

Official: <https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/freertos_idf.html> and
<https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/system/wdts.html>

## What already runs

- `setup()` and `loop()` run in `loopTask`: core 1, priority 1, 8 KB stack
  (`SET_LOOP_TASK_STACK_SIZE(16 * 1024);` at file scope enlarges it).
- Wi-Fi and Bluetooth run mainly on core 0 at high priority.
- Higher number means higher priority. The tick is 1 ms.
- Stack sizes in `xTaskCreate` are in **bytes** on the ESP32.

## Non-blocking timing

```cpp
class Every {
 public:
  explicit Every(uint32_t periodMs) : periodMs_(periodMs) {}

  bool due() {
    if (millis() - last_ < periodMs_) return false;   // unsigned subtraction survives rollover
    last_ = millis();
    return true;
  }

 private:
  const uint32_t periodMs_;
  uint32_t last_ = 0;
};

Every blink(500), report(1000);

void setup() {
  Serial.begin(115200);
  pinMode(2, OUTPUT);
}

void loop() {
  if (blink.due()) digitalWrite(2, !digitalRead(2));
  if (report.due()) Serial.println(millis());
}
```

Start with `loop()` and timers. Add a task for work that blocks or needs a steady rate.

## Task, queue, mutex

```cpp
struct Reading {
  uint32_t ms;
  int value;
};

class SensorTask {
 public:
  SensorTask(int pin, SemaphoreHandle_t &busLock) : pin_(pin), busLock_(busLock) {}

  bool begin() {
    queue_ = xQueueCreate(8, sizeof(Reading));
    return queue_ && xTaskCreatePinnedToCore(entry, "sensor", 4096, this, 2, nullptr, 1) == pdPASS;
  }
  bool receive(Reading &out, uint32_t waitMs) {
    return xQueueReceive(queue_, &out, pdMS_TO_TICKS(waitMs)) == pdTRUE;
  }

 private:
  static void entry(void *self) { static_cast<SensorTask *>(self)->run(); }

  void run() {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {                                           // a task never returns
      if (xSemaphoreTake(busLock_, pdMS_TO_TICKS(10)) == pdTRUE) {
        Reading r{millis(), analogRead(pin_)};           // stands for a shared-bus read
        xSemaphoreGive(busLock_);
        xQueueSend(queue_, &r, 0);                       // copies; drops when full
      }
      vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));         // steady 50 Hz
    }
  }

  const int pin_;
  SemaphoreHandle_t &busLock_;
  QueueHandle_t queue_ = nullptr;
};

SemaphoreHandle_t busLock;
SensorTask sensor(34, busLock);

void setup() {
  Serial.begin(115200);
  busLock = xSemaphoreCreateMutex();                     // before the task starts
  if (!sensor.begin()) Serial.println("sensor task failed");
}

void loop() {
  Reading r;
  if (sensor.receive(r, 100)) Serial.println(r.value);
}
```

| Need | Use |
|---|---|
| pass data between tasks or from an ISR | queue |
| only the newest value | queue of length 1 with `xQueueOverwrite` |
| exclusive use of a bus or structure | mutex (tasks only) |
| wake one task from an ISR | task notification |
| a few words shared with an ISR or the other core | `portMUX_TYPE` critical section |

`volatile` stops the compiler caching a value. Multi-word values and read-modify-write need a lock as well.

## ISR with a lock and a notification

```cpp
class EdgeWorker {
 public:
  explicit EdgeWorker(int pin) : pin_(pin) {}

  void begin() {
    xTaskCreate(entry, "worker", 4096, this, 3, &task_);   // before the interrupt
    pinMode(pin_, INPUT_PULLUP);
    attachInterruptArg(pin_, isr, this, FALLING);
  }

 private:
  static void ARDUINO_ISR_ATTR isr(void *self) { static_cast<EdgeWorker *>(self)->onEdge(); }
  static void entry(void *self) { static_cast<EdgeWorker *>(self)->run(); }

  void ARDUINO_ISR_ATTR onEdge() {
    portENTER_CRITICAL_ISR(&mux_);
    total_ = total_ + 1;
    portEXIT_CRITICAL_ISR(&mux_);
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task_, &woken);
    if (woken) portYIELD_FROM_ISR();
  }
  void run() {
    for (;;) {
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
      portENTER_CRITICAL(&mux_);
      uint64_t copy = total_;
      portEXIT_CRITICAL(&mux_);
      (void)copy;
    }
  }

  const int pin_;
  TaskHandle_t task_ = nullptr;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  volatile uint64_t total_ = 0;
};

EdgeWorker worker(27);

void setup() { worker.begin(); }
void loop() {}
```

## ISR rules

- Mark it `ARDUINO_ISR_ATTR` or `IRAM_ATTR`. An ISR that must run during flash writes keeps its code in IRAM and
  its data in `DRAM_ATTR`.
- Keep it to microseconds: set a flag, copy, notify.
- Leave `Serial`, `delay`, `Wire`, heap allocation, `String` and floating point to a task.
- Call only the `...FromISR` forms of FreeRTOS functions.
- Network callbacks (Wi-Fi events, ESP-NOW) run in system tasks: keep them short and hand data over through a
  queue.

## Watchdogs

| Watchdog | Fires when | Default in the Arduino core |
|---|---|---|
| interrupt | interrupts stay blocked | on |
| task, idle task of core 0 | a task starves core 0 | on, 5 s |
| task, `loopTask` | `loop()` stalls | off: `enableLoopWDT()` turns it on |

A task on core 0 that stays busy starves its idle task. Block in it (`vTaskDelay`, queue receive).

```cpp
#include <esp_task_wdt.h>

class LoopWatchdog {
 public:
  explicit LoopWatchdog(uint32_t timeoutMs) : timeoutMs_(timeoutMs) {}

  bool begin() {
    esp_task_wdt_config_t cfg = {.timeout_ms = timeoutMs_, .idle_core_mask = 1, .trigger_panic = true};
    if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) return false;   // the core has already started it
    enableLoopWDT();                                              // fed after each loop() pass
    return true;
  }

 private:
  const uint32_t timeoutMs_;
};

LoopWatchdog watchdog(2000);

void setup() { watchdog.begin(); }
void loop() { delay(10); }
```

Another task joins with `esp_task_wdt_add(NULL)` and calls `esp_task_wdt_reset()` after real progress. 2.x:
`esp_task_wdt_init(seconds, panic)`.

A watchdog resets a stuck program. The command timeout in
[firmware:structure](../../structure/SKILL.md) stays necessary.
