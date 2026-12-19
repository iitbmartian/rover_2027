# Test report: CI compiles imported firmware projects

Local run of commit `5db44482`, then the first CI run of the pull request on `2d8054e7`. All 29 STM32 projects compile
and link in both. CI found that the ESP32 `power_box` did not compile. `main` has since replaced that sketch (#190, #200), and
this branch takes the new one unchanged.

## What was tested

| Item | Value |
|---|---|
| Date | 2026-12-19 |
| Branch | `ci/imported-firmware` |
| Commit base | `0d7d2a63` (`origin/main`) |
| Tree id | `052ceeb3ab028ef9b620132cdd1cc6795a7a8d9b` |
| Machine | Windows 11, Python 3.11.9, without ROS or Docker |
| ARM compiler | xPack GNU Arm Embedded GCC 13.2.1 |
| ESP32 | arduino-cli 0.35.3, core 3.3.13, DHT sensor library 1.4.7, Adafruit Unified Sensor 1.2.0, NimBLE-Arduino 2.6.0, WebSockets 2.7.2 |
| Host compiler | MinGW gcc, 32-bit |
| ruff | 0.17.7; CI pins 0.6.9 |

## Change areas

| Area | Verified by | Left unverified |
|---|---|---|
| `affected.py`, `gate.py`, `project_build.py`, `firmware_check.py`, `manifest.py` | tool tests, and real STM32 builds | |
| `ci.yml` | `test_workflows.py`, the CI run below | |
| STM32 build command | 29 projects compiled and linked, locally and in CI | |
| ESP32 build command, `power_box` | tool test, local build after merging #200 | running on a board |
| `Blackpill_Wheel_Node` | compiled and linked | running on a board |
| CI diagrams | `draw.py --check`: 11 diagrams, 0 problems | |

## Results

| Check | Result |
|---|---|
| tests of the changed scripts (6 files) | 161 passed, 0 failed |
| all tool tests | 614 passed, 8 failed, 4 skipped, 18 files not collected; see [Failures](#failures) |
| STM32 compile and link | 29 of 29, 0 warnings, 314 s with the host tests |
| host tests | 4 projects passed, 1 failed; see [Failures](#failures) |
| ruff check and format on the changed Python | passed |
| `test_check`, `dep_lint`, `check_file_size`, `frame_check`, `message_check`, `configs_check` | 0 problems |

The 14 STM32 projects of #182 (commit `bcbcb37f`) were compiled with the same commands: 14 of 14, 0 warnings. That
branch deletes the steering filter and its host tests, so those projects have none.

ESP32 `power_box` after merging #200 (`ef572568`): compiled, 0 warnings, 1187616 bytes (90% of the default partition).
The tests of the changed scripts, `test_ci_image.py` and `test_run_layer.py` ran on the merge of #200: 188 passed.

## CI run

[Run 50456675177](https://github.com/iitbmartian/rover_2027/actions/runs/50456675177) of `2d8054e7`:

| Job | Result |
|---|---|
| `0 scope`, `1 lint`, `2 unit`, `3 ros2` | passed |
| `3 firmware` | 29 of 29 STM32 projects compiled, 5 of 5 projects with host tests passed, `power_box` failed |
| `gate` | failed, on `3 firmware` |

[Run 50467179915](https://github.com/iitbmartian/rover_2027/actions/runs/50467179915) of `87c4051e`, with the sketch of
#190: `3 firmware` passed, with `1 lint` and `2 unit`. A newer push cancelled the ROS 2 jobs.

## Failures

| Failure | Cause | From this change |
|---|---|---|
| CI: `power_box` does not compile | its global variable `alarm` clashes with the C function `alarm()` of core 3.3.13. Renamed in `63852fb5`, then replaced by the sketch of #190, which has no such variable | no: the sketch on `main` has it, and CI had not compiled it before |
| local: host test `ekf_math_offline_test.c`, "alpha=1.0 is exact gyro passthrough" | exact float comparison with the x87 maths of the 32-bit host compiler. It passes with `-msse2 -mfpmath=sse`, the default on 64-bit Linux, and it passed in CI | no |
| 18 test files not collected, 8 failed tool tests | Linux or ROS modules missing on Windows. `test_params_live.py` fails on a varying set of tests from run to run | no: unmodified `main` gives the same 18 and 7 failures, and varies in the same file |

## Not run

| Item | Why |
|---|---|
| `rover test lint`, `rover build`, stages 2 and 3 locally | Docker Desktop does not start; CI ran them |
| simulator | CI and build files only |
| board | a person flashes and tests |

## Reproduce

```bash
python3 -m pytest src/tests/tools/tests/test_project_build.py src/tests/tools/tests/test_affected.py \
  src/tests/tools/tests/test_gate.py src/tests/tools/tests/test_board_framework.py \
  src/tests/tools/tests/test_workflows.py src/tests/tools/tests/test_test_check.py
python3 src/tests/tools/run/project_build.py --projects all
```
