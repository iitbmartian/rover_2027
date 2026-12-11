# Firmware

Code that runs on the rover's microcontroller boards. It is outside `src/`: colcon and ROS never build it.

| Folder | For |
|---|---|
| `stm32/` | the STM32 boards on the CAN bus (wheels, wrist, base, gripper) |
| `esp32/` | the ESP32 boards (biobox and others) |

The boards, chips and CAN controllers are listed in [`../docs/hardware`](../docs/hardware/README.md).

The STM32 projects (`stm32/Blackpill_*`) are copied from the `wheel-f401-kf-update` branch of `MRT_STM32_26_27`,
for drive testing. The four wheel projects (`stm32/Blackpill_Wheel_Node_{1,FL,BR,BL}_F401`) are copied unchanged from
`main` of `MRT_STM32_26_27` at `fc812b0` (2026-12-11), without the build output. The wheel nodes ignore the AS5600
magnet status. The fr board's `CONFIG_HASH` (`0xb76e`) is not the `0xb76c` this branch's `configs/` gave on
2026-12-11, so ROS reports fr as flashed with another configuration until the generated header replaces the
placeholder; fl, br and bl carry the hashes `configs/` gave. The wheel projects do not follow the rule below yet (no
`board.yaml`, no tests), and their `board_config.h` is a placeholder.

## The rule for board code

**Message and safety logic goes in plain C or C++ files that make no chip calls**: encoding and decoding frames,
limits and command timeouts take bytes and the time as arguments. The files that call the HAL or Arduino call them.
This is what lets the same code run on a PC against the ROS driver. Every board folder needs a `board.yaml` and
four tests: see [`../src/tests/ros2/firmware`](../src/tests/ros2/firmware/README.md).

The firmware skills are in [`../.claude/skills/firmware`](../.claude/skills/firmware).
