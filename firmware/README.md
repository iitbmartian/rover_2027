# Firmware

Code that runs on the rover's microcontroller boards. It is outside `src/`: colcon and ROS never build it.

| Folder | For |
|---|---|
| `stm32/` | the STM32 boards on the CAN bus (wheels, wrist, base, gripper) |
| `esp32/` | the ESP32 boards (biobox and others) |

The boards, chips and CAN controllers are listed in [`../docs/hardware`](../docs/hardware/README.md).

Empty for now: the code is added later.

## The rule for board code

**Message and safety logic goes in plain C or C++ files that make no chip calls**: encoding and decoding frames,
limits and command timeouts take bytes and the time as arguments. The files that call the HAL or Arduino call them.
This is what lets the same code run on a PC against the ROS driver. Every board folder needs a `board.yaml` and
four tests: see [`../src/tests/ros2/firmware`](../src/tests/ros2/firmware/README.md).

The firmware skills are in [`../.claude/skills/firmware`](../.claude/skills/firmware).
