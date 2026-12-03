# Firmware

Code that runs on the rover's microcontroller boards. It is outside `src/`: colcon and ROS never build it.

| Folder | For |
|---|---|
| `stm32/` | the STM32 boards on the CAN bus (wheels, wrist, base, gripper) |
| `esp32/` | the ESP32 boards (biobox and others) |
| `.claude/skills/` | checklists for working on this code |

Empty for now: the code is added later.

| Skill | Use it when |
|---|---|
| `firmware-structure` | writing or changing any board code |
| `firmware-review` | looking for faults in board code |
| `can-protocol` | anything that touches a CAN id or frame |
| `stm32-change` | fixing or adding something on an STM32 board |
| `esp32-change` | the same on an ESP32 board |
