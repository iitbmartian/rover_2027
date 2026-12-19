# STM32

The team's STM32 board projects (STM32CubeIDE), imported as they are: each folder is one CubeIDE project with
its own `Drivers/`, and the code is unchanged. Build output (`Debug/`, `Release/`) is left out.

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

Frame layouts and ids come from `configs/can/` at the repository root: see the `can-protocol` skill.
