# Firmware tests

Stage 3 ties each board under `firmware/<chip>/<board>` to ROS 2. The first board is the biobox,
`firmware/esp32/biobox`. The framework is also proven on a sample board in
`src/tests/support/boards/sample`, which is test code and is never flashed.

## The four tests of a board

| File in `src/tests/ros2/firmware/<board>/` | Class | Proves |
|---|---|---|
| `test_settings.py` | `suites.SettingsSuite` | the configuration header, `board.yaml` and the ROS YAML agree |
| `test_frames.py` | `suites.FramesSuite` | the board's encode and decode match `rover_can_bus`'s codec both ways, edge values included |
| `test_talk.py` | `talk.TalkSuite` | the board's logic against the ROS driver: command, reply, silence, driver stopped and killed |
| `test_build.py` | `suites.BuildSuite` | the STM32 or ESP32 project compiles |

## Adding a board

1. Keep message and safety logic in files free of chip calls ([`firmware/README.md`](../../../../firmware/README.md)).
2. Write `firmware/<chip>/<board>/board.yaml`. Copy the sample's. It holds the link (`can`, `udp`, `tcp`), the
   header, the portable sources, the build command (`{out}` is a scratch folder), the ROS driver folders, every
   `#define` of the header, the messages and what the talk test sends.
3. Write `host.cpp` in the suite folder: a thin shell over the board's logic that provides
   [`host_abi.h`](../../support/boards/board_tests/host_abi.h).
4. Add the four test files, each with one class:

```python
import pytest
from board_tests.suites import SettingsSuite

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "wrist"
```

The header names `<MESSAGE>_TYPE`, `<MESSAGE>_LENGTH` and `<MESSAGE>_<FIELD>_SCALE` (when the scale is not 1) are
required, as are `COMMAND_TIMEOUT_MS` and, on CAN, `NODE_ID`, the last two with their `ros:` place. Give every other
period or timeout its `ros:` place too. A message's `file` and `key` point at a ROS YAML block
`{type, length, <field>: {offset, type, scale, mask}}`.

A CAN board talks to `rover_can_bus`'s `can_bus` node (`can: {device: ..., bus_file: ...}` when they differ from the
board's name and `configs/can/driver.yaml`). A Wi-Fi board, or a CAN board that should be driven through its own node,
overrides `TalkSuite.make_driver` with a `RosDriver`, as the sample's `test_talk.py` does.

The repository rules (`test_check.py`) require the manifest, `host.cpp` and the four files, and refuse chip headers
in the portable sources.

## Running

On Ubuntu with ROS 2 Jazzy, from the repository root:

```bash
python3 src/tests/tools/run/board_runner.py packages        # build these first
source install/setup.bash
python3 src/tests/tools/run/board_runner.py test --boards "wrist"
```

CAN talk tests need `vcan0`, build tests need `arm-none-eabi-gcc` or `arduino-cli`. Without them the tests are
skipped and the row reads `incomplete`. CI sets `BUS_TESTS_REQUIRED=1` and `BOARD_BUILD_REQUIRED=1`, which turn
those skips into failures. These suites are run by `board_runner.py` alone, apart from `colcon test`.

## What CI selects

[What a change runs](../../../../docs/ci/selection.md#boards) says which boards a change selects.

The job `3 firmware` is skipped when no board and no imported project is selected, and the `gate` job prints
`no boards yet` or `no board selected`, and the imported projects it covered. A compiler is installed only for a
chip that has a selected board or imported project. Imported projects (the folders `firmware/<chip>/imported.txt`
lists) take a compile check and their host tests instead of the four tests: `src/tests/tools/run/project_build.py`.
