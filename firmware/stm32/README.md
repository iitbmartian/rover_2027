# STM32

The team's STM32 board projects (STM32CubeIDE), imported as they are: each folder is one CubeIDE project with
its own `Drivers/`. Build output (`Debug/`, `Release/`) is left out.

The projects the rover runs:

| Board | Project |
|---|---|
| fr, fl, br, bl wheels | `Blackpill_Wheel_Node_1_F401` (fr), `_FL_F401`, `_BR_F401`, `_BL_F401` |
| wrist | `Blackpill_Wrist_Node_F401` |
| link base | `Blackpill_LB_Node_F401` |
| gripper | `Blackpill_Gripper_Node_F401` |

The same names without `_F401` are the F411 versions of these boards. The other folders are older versions, test rigs
and other robots, kept as they came.

[`CAN_MESSAGES.md`](CAN_MESSAGES.md) lists the CAN frames these boards send and accept, and what ROS has to change to
read them. **The ROS configuration on `main` does not match them yet: read it before flashing a board.**
`WHEEL_FIRMWARE_CONTEXT.md` describes the wheel firmware.

Every project here is listed in [`imported.txt`](imported.txt): the board rule (a `board.yaml` and four tests,
[`../README.md`](../README.md)) does not apply to them, and lint and pre-commit skip them. A board written to the
rule gets its own folder and is not listed there.

Build: open the project in STM32CubeIDE and build it. A person flashes and tests the boards.

CI compiles and links each project a pull request changes with `arm-none-eabi-gcc`, from `Core/Src`, the HAL sources in
`Drivers/` and `Core/Startup`, with the `*_FLASH.ld` linker script. A compile error fails the run; warnings are
counted. A `<module>_host_test.c` or `<module>_offline_test.c` in the project folder is built with `gcc`, with
`Core/Src/<module>.c` when that file exists, and run: a non-zero exit fails. On a Linux machine with the compilers:

```bash
python3 src/tests/tools/run/project_build.py --projects "stm32/Blackpill_Wheel_Node_1_F401"
```

A project on a part that `PARTS` in [`project_build.py`](../../src/tests/tools/run/project_build.py) does not name
fails until the part is added there.

Frame layouts and ids come from `configs/can/` at the repository root: see the `can-protocol` skill.
