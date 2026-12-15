# Firmware

Code that runs on the rover's microcontroller boards. It is outside `src/`: colcon and ROS never build it.

| Folder | For |
|---|---|
| `stm32/` | the STM32 boards on the CAN bus (wheels, wrist, base, gripper) |
| `esp32/` | the ESP32 boards (biobox and others) |

The boards, chips and CAN controllers are listed in [`../docs/hardware`](../docs/hardware/README.md).

`stm32/` holds the team's STM32 board projects, imported as they are. `esp32/` holds the biobox board, which
follows the rule below.

## The rule for board code

**Message and safety logic goes in plain C or C++ files that make no chip calls**: encoding and decoding frames,
limits and command timeouts take bytes and the time as arguments. The files that call the HAL or Arduino call them.
This is what lets the same code run on a PC against the ROS driver. Every board folder needs a `board.yaml` and
four tests: see [`../src/tests/ros2/firmware`](../src/tests/ros2/firmware/README.md). The imported projects that
[`stm32/imported.txt`](stm32/imported.txt) names do not follow this rule yet: they have no `board.yaml` or tests.
CI compiles an imported project that a pull request changes, and builds and runs the `*_host_test.c` and
`*_offline_test.c` files in its folder. A compile error or a failing host test fails the run
([imported projects](../docs/ci/stages.md#3-firmware)). A new CubeIDE or Arduino project can start the same way: add
its folder name to `imported.txt`.

The firmware skills are in [`../.claude/skills/firmware`](../.claude/skills/firmware).
