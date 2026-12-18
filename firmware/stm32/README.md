# STM32

The team's STM32 board projects (STM32CubeIDE), imported as they are: each folder is one CubeIDE project with
its own `Drivers/`, and the code is unchanged. Build output (`Debug/`, `Release/`) is left out.

The projects the rover runs:

| Board | Project |
|---|---|
| fr, fl, br, bl wheels | [`wheel_board`](wheel_board), one image per wheel (`make BOARD=fl`); not yet run on a board |
| wrist | `Blackpill_Wrist_Node_F401` |
| link base | `Blackpill_LB_Node_F401` |
| gripper | `Blackpill_Gripper_Node_F401` |

The other folders are older versions, test rigs and other robots, kept as they came. `WHEEL_FIRMWARE_CONTEXT.md`
describes the protocol 1 wheel projects (`Blackpill_Wheel_Node_*_F401`), which the ROS side no longer accepts.

`common/` holds the C that boards share, free of chip calls, with its tests (`test_common_*.py`) in `src/tests/ros2/firmware/wheel_board`.

Every imported project here is listed in [`imported.txt`](imported.txt): the board rule (a `board.yaml` and four tests,
[`../README.md`](../README.md)) does not apply to them, and lint and pre-commit skip them. A board written to the
rule gets its own folder and is not listed there.

Build: open the project in STM32CubeIDE and build it. A person flashes and tests the boards.

Frame layouts and ids come from `configs/can/` at the repository root: see the `can-protocol` skill.
