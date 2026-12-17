# Testable logic: portable files, HAL adapter and the four CI checks

Sources: [firmware tests](../../../../../../src/tests/ros2/firmware/README.md),
[the board rule](../../../../../../firmware/README.md),
[`host_abi.h`](../../../../../../src/tests/support/boards/board_tests/host_abi.h),
[code:structure, firmware](../../../../code/skills/structure/references/firmware.md).

## The split

| File | Holds | Chip headers | Built for |
|---|---|---|---|
| `config.h` | every setting of the board | portable | board and PC |
| `<feature>.c/.h` | decode, encode, limits, timeouts, control | portable | board and PC |
| `<feature>_hal.c/.h` | pins, timers, bus driver, `HAL_GetTick` | HAL | board |
| CubeMX `main.c` | init order and calls, inside `USER CODE` | HAL | board |
| `host.cpp` (suite folder) | the PC's stand-in for the adapter | portable | PC |

Portable files take bytes and the time as arguments and return values or fill a struct. The adapter moves those
values to registers. A decision (`if` on a command, a limit or a time) belongs in the portable file.

- A decode function returns the value on the wire and refuses a wrong length. Limits are applied afterwards, because
  the frames check sends every edge value of each field and expects to read it back.
- An encode function rounds to the nearest raw step, as `rover_can_bus`'s codec does, and its caller keeps the value in
  range.

## Example board

The example drives one joint by effort (-1 to 1). It lists every file of a board named `joint_demo`. The two files
under `ros/` stand in for the ROS package configuration: a rover board points its `file:` entries at
`src/hardware/**/config`. It leaves out `can:`, as the firmware tests README describes.

**Warning: a flashed example drives whatever is wired to the motor pins.** A joint can move into its end stop or a
person. A person checks pins and `MAX_OUTPUT` against the real board, unloads the joint and keeps the power stop in
reach before flashing.

### Board folder

File `firmware/stm32/joint_demo/config.h`:

```c
/* Values of joint_demo, kept by hand. board.yaml holds the same. */
#pragma once

#define NODE_ID 12
#define COMMAND_TIMEOUT_MS 200
#define MAX_OUTPUT 0.5
#define DRIVE_TYPE 18
#define DRIVE_LENGTH 2
#define DRIVE_EFFORT_SCALE 0.001
#define PING_TYPE 2
#define PING_LENGTH 2
#define STATUS_TYPE 6
#define STATUS_LENGTH 4
#define STATUS_OUTPUT_SCALE 0.001
```

File `firmware/stm32/joint_demo/joint.h`:

```c
/* Messages and safety of the joint. Time and bytes come from the caller. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

#if !defined(COMMAND_TIMEOUT_MS) || !defined(MAX_OUTPUT) || !defined(NODE_ID)
#error "config.h is missing a value"
#endif

typedef struct {
    double output;                  /* effort given to the motor, -MAX_OUTPUT to MAX_OUTPUT */
    uint32_t commanded_ms;
    bool have_command;
    uint8_t reply[STATUS_LENGTH];
    bool reply_waiting;
} joint_t;

bool joint_decode_drive(const uint8_t *data, uint32_t length, double *effort);
bool joint_decode_ping(const uint8_t *data, uint32_t length, uint16_t *token);
void joint_encode_status(uint16_t token, double output, uint8_t *data);

void joint_init(joint_t *self);
void joint_message(joint_t *self, uint8_t type, const uint8_t *data, uint32_t length, uint32_t now_ms);
void joint_tick(joint_t *self, uint32_t now_ms);
bool joint_take_reply(joint_t *self, uint8_t *data);    /* STATUS_LENGTH bytes */
```

File `firmware/stm32/joint_demo/joint.c`:

```c
#include "joint.h"

#include <string.h>

static uint16_t get_u16(const uint8_t *data) { return (uint16_t)(data[0] | (data[1] << 8)); }

static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

bool joint_decode_drive(const uint8_t *data, uint32_t length, double *effort)
{
    if (length != DRIVE_LENGTH) return false;
    *effort = (int16_t)get_u16(data) * DRIVE_EFFORT_SCALE;
    return true;
}

bool joint_decode_ping(const uint8_t *data, uint32_t length, uint16_t *token)
{
    if (length != PING_LENGTH) return false;
    *token = get_u16(data);
    return true;
}

void joint_encode_status(uint16_t token, double output, uint8_t *data)
{
    double raw = output / STATUS_OUTPUT_SCALE;
    put_u16(data, token);
    put_u16(data + 2, (uint16_t)(int16_t)(raw < 0 ? raw - 0.5 : raw + 0.5));
}

void joint_init(joint_t *self) { memset(self, 0, sizeof *self); }

void joint_message(joint_t *self, uint8_t type, const uint8_t *data, uint32_t length, uint32_t now_ms)
{
    double effort;
    uint16_t token;
    if (type == DRIVE_TYPE && joint_decode_drive(data, length, &effort)) {
        if (effort > MAX_OUTPUT) effort = MAX_OUTPUT;
        if (effort < -MAX_OUTPUT) effort = -MAX_OUTPUT;
        self->output = effort;
        self->commanded_ms = now_ms;
        self->have_command = true;
    } else if (type == PING_TYPE && joint_decode_ping(data, length, &token)) {
        joint_encode_status(token, self->output, self->reply);
        self->reply_waiting = true;
    }
}

void joint_tick(joint_t *self, uint32_t now_ms)
{
    if (self->have_command && now_ms - self->commanded_ms > COMMAND_TIMEOUT_MS) {
        self->have_command = false;
    }
    if (!self->have_command) self->output = 0;
}

bool joint_take_reply(joint_t *self, uint8_t *data)
{
    if (!self->reply_waiting) return false;
    memcpy(data, self->reply, STATUS_LENGTH);
    self->reply_waiting = false;
    return true;
}
```

File `firmware/stm32/joint_demo/joint_hal.h`:

```c
/* The chip side of the joint: PWM, direction pin and time. */
#pragma once

#include "joint.h"
#include "main.h"

typedef struct {
    joint_t joint;
    TIM_HandleTypeDef *pwm;
    uint32_t channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
} joint_hal_t;

HAL_StatusTypeDef joint_hal_start(joint_hal_t *self);
/* One received frame: bus id and data. The CAN driver calls it from the main loop. */
void joint_hal_frame(joint_hal_t *self, uint32_t id, const uint8_t *data, uint32_t length);
void joint_hal_poll(joint_hal_t *self);
```

File `firmware/stm32/joint_demo/joint_hal.c`:

```c
#include "joint_hal.h"

static void joint_hal_apply(const joint_hal_t *self)
{
    double effort = self->joint.output;
    uint32_t top = __HAL_TIM_GET_AUTORELOAD(self->pwm) + 1u;
    HAL_GPIO_WritePin(self->dir_port, self->dir_pin, effort < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(self->pwm, self->channel, (uint32_t)((effort < 0 ? -effort : effort) * top));
}

HAL_StatusTypeDef joint_hal_start(joint_hal_t *self)
{
    joint_init(&self->joint);
    joint_hal_apply(self);                          /* zero duty before the output starts */
    return HAL_TIM_PWM_Start(self->pwm, self->channel);
}

void joint_hal_frame(joint_hal_t *self, uint32_t id, const uint8_t *data, uint32_t length)
{
    if (id >> 5 != NODE_ID) return;                 /* bus id = node << 5 | type */
    joint_message(&self->joint, (uint8_t)(id & 31u), data, length, HAL_GetTick());
}

void joint_hal_poll(joint_hal_t *self)
{
    joint_tick(&self->joint, HAL_GetTick());
    joint_hal_apply(self);
}
```

A CubeMX project holds one `joint_hal_t`, calls `joint_hal_start` in `USER CODE BEGIN 2` and `joint_hal_poll` in the
main loop. The reply from `joint_take_reply` goes to the CAN driver ([external CAN](can-controller.md)) with id
`NODE_ID << 5 | STATUS_TYPE`. The id shift is `id_shift` in `configs/can/buses.yaml`.

File `firmware/stm32/joint_demo/main.c`:

```c
/* Stands where the CubeMX project would: it shows that the logic builds for the chip. */
#include "joint.h"

static joint_t joint;
static volatile uint32_t milliseconds;

int main(void)
{
    joint_init(&joint);
    for (;;) joint_tick(&joint, milliseconds);
}
```

File `firmware/stm32/joint_demo/board.yaml`:

```yaml
board: joint_demo
link: can
header: config.h
sources: [joint.c]
build: [arm-none-eabi-gcc, -mcpu=cortex-m4, -mthumb, -Wall, -Werror, --specs=nosys.specs,
        main.c, joint.c, -o, "{out}/joint_demo.elf"]
driver: []
can: {bus_file: src/tests/ros2/firmware/joint_demo/ros/can_bus.yaml, device: joint_demo}
settings:
  NODE_ID:
    value: 12
    ros:
      file: src/tests/ros2/firmware/joint_demo/ros/can_bus.yaml
      key: can_bus_can0.ros__parameters.device.joint_demo.node_id
  COMMAND_TIMEOUT_MS:
    value: 200
    ros:
      file: src/tests/ros2/firmware/joint_demo/ros/can_bus.yaml
      key: can_bus_can0.ros__parameters.command_timeout
      factor: 1000
  MAX_OUTPUT: {value: 0.5}
  DRIVE_TYPE: {value: 18}
  DRIVE_LENGTH: {value: 2}
  DRIVE_EFFORT_SCALE: {value: 0.001}
  PING_TYPE: {value: 2}
  PING_LENGTH: {value: 2}
  STATUS_TYPE: {value: 6}
  STATUS_LENGTH: {value: 4}
  STATUS_OUTPUT_SCALE: {value: 0.001}
messages:
  drive: {to: board, file: src/tests/ros2/firmware/joint_demo/ros/messages.yaml, key: joint_demo.ros__parameters.drive}
  ping: {to: board, file: src/tests/ros2/firmware/joint_demo/ros/messages.yaml, key: joint_demo.ros__parameters.ping}
  status: {to: ros, file: src/tests/ros2/firmware/joint_demo/ros/messages.yaml, key: joint_demo.ros__parameters.status}
talk:
  command: {message: drive, values: {effort: 0.25}}
  safe: {effort: 0}
  request: {message: ping, values: {token: 513}, reply: status, expect: {token: 513, output: 0}}
```

`settings` lists every `#define` of the header. A CubeMX project replaces `build` with its own command, such as
`[make, -j4, "BUILD_DIR={out}"]`, so CI compiles the adapter and the HAL too.

### Suite folder

File `src/tests/ros2/firmware/joint_demo/ros/can_bus.yaml`:

```yaml
can_bus_can0:
  ros__parameters:
    autostart: true
    id_shift: 5
    command_timeout: 0.2
    devices: [joint_demo]
    device:
      joint_demo: {node_id: 12, class: joint_demo}
    classes: [joint_demo]
    class:
      joint_demo:
        tx: [drive, ping]
        drive: {type: 18, kind: command, length: 2, safe: [0, 0]}
        ping: {type: 2, kind: command, length: 2}
```

File `src/tests/ros2/firmware/joint_demo/ros/messages.yaml`:

```yaml
joint_demo:
  ros__parameters:
    drive: {type: 18, length: 2, effort: {offset: 0, type: int16, scale: 0.001}}
    ping: {type: 2, length: 2, token: {offset: 0, type: uint16}}
    status:
      type: 6
      length: 4
      token: {offset: 0, type: uint16}
      output: {offset: 2, type: int16, scale: 0.001}
```

File `src/tests/ros2/firmware/joint_demo/host.cpp`:

```cpp
// joint_demo on the PC, in the place of joint_hal.c and the CAN driver.
#include <cstring>
#include <string>

extern "C" {
#include "joint.h"
}
#include "host_abi.h"

namespace
{
joint_t joint;
}

void board_start(const char *, uint32_t) {joint_init(&joint);}

void board_receive(uint32_t id, const uint8_t * data, uint32_t length, uint32_t now_ms)
{
  if (id >> 5 == NODE_ID) {
    joint_message(&joint, id & 31, data, length, now_ms);
  }
}

void board_tick(uint32_t now_ms) {joint_tick(&joint, now_ms);}

int board_take(uint32_t * id, uint8_t * data)
{
  if (!joint_take_reply(&joint, data)) {
    return -1;
  }
  *id = NODE_ID << 5 | STATUS_TYPE;
  return STATUS_LENGTH;
}

double board_output(const char *) {return joint.output;}

int board_encode(const char * message, const double * values, uint8_t * data)
{
  if (std::string(message) != "status") {
    return -1;
  }
  joint_encode_status(static_cast<uint16_t>(values[0]), values[1], data);
  return STATUS_LENGTH;
}

int board_decode(const char * message, const uint8_t * data, uint32_t length, double * values)
{
  if (std::string(message) == "drive") {
    return joint_decode_drive(data, length, values) ? 0 : -1;
  }
  uint16_t token = 0;
  if (std::string(message) != "ping" || !joint_decode_ping(data, length, &token)) {
    return -1;
  }
  values[0] = token;
  return 0;
}
```

File `src/tests/ros2/firmware/joint_demo/test_settings.py`:

```python
import pytest
from board_tests.suites import SettingsSuite

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "joint_demo"
```

File `src/tests/ros2/firmware/joint_demo/test_frames.py`:

```python
import pytest
from board_tests.suites import FramesSuite

pytestmark = pytest.mark.ros


class TestFrames(FramesSuite):
    name = "joint_demo"
```

File `src/tests/ros2/firmware/joint_demo/test_talk.py`:

```python
import pytest
from board_tests.talk import TalkSuite

pytestmark = pytest.mark.ros


class TestTalk(TalkSuite):
    name = "joint_demo"
```

File `src/tests/ros2/firmware/joint_demo/test_build.py`:

```python
import pytest
from board_tests.suites import BuildSuite

pytestmark = pytest.mark.ros


class TestBuild(BuildSuite):
    name = "joint_demo"
```

## Running

The commands are in the [firmware tests README](../../../../../../src/tests/ros2/firmware/README.md#running). The
talk check of a CAN board needs `vcan0`. A kernel built without `CONFIG_CAN_VCAN`, such as the WSL2 kernel 6.6 under
Docker Desktop, skips it and the row reads `incomplete`.

Status of this example: settings, frames and build pass in a scratch copy of the repository. The talk behaviour
passes there over a UDP stand-in link. The CAN talk check and the hardware are untested.
