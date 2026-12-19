# Test report: CI compiles imported firmware projects

Partial run of commit `5db44482`. All 29 STM32 projects compile and link. The ESP32 build and the workflow on GitHub
were not run locally: the first CI run of the pull request covers both.

## What was tested

| Item | Value |
|---|---|
| Date | 2026-12-19 |
| Branch | `ci/imported-firmware` |
| Commit base | `0d7d2a63` (`origin/main`) |
| Tree id | `052ceeb3ab028ef9b620132cdd1cc6795a7a8d9b` |
| Machine | Windows 11, Python 3.11.9, without ROS or Docker |
| ARM compiler | xPack GNU Arm Embedded GCC 13.2.1 |
| Host compiler | MinGW gcc, 32-bit |
| ruff | 0.17.7; CI pins 0.6.9 |

## Change areas

| Area | Verified by | Left unverified |
|---|---|---|
| `affected.py`, `gate.py`, `project_build.py`, `firmware_check.py`, `manifest.py` | tool tests, and real STM32 builds | |
| `ci.yml` | `test_workflows.py`, reading | behaviour on GitHub |
| STM32 build command | 29 projects compiled and linked | Ubuntu's own gcc package |
| ESP32 build command | tool test of the command line | a real `arduino-cli` build of `power_box` |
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

## Failures

| Failure | Cause | From this change |
|---|---|---|
| host test `ekf_math_offline_test.c`, "alpha=1.0 is exact gyro passthrough" | exact float comparison with the x87 maths of the 32-bit host compiler. It passes with `-msse2 -mfpmath=sse`, the default on 64-bit Linux | no |
| 18 test files not collected, 8 failed tool tests | Linux or ROS modules missing on Windows. `test_params_live.py` fails on a varying set of tests from run to run | no: unmodified `main` gives the same 18 and 7 failures, and varies in the same file |

## Not run

| Item | Why |
|---|---|
| ESP32 `power_box` build | `arduino-cli` is not installed here |
| `rover test lint`, `rover build`, stages 2 and 3 in the container | Docker Desktop does not start |
| simulator | CI and build files only |
| board | a person flashes and tests |

## Reproduce

```bash
python3 -m pytest src/tests/tools/tests/test_project_build.py src/tests/tools/tests/test_affected.py \
  src/tests/tools/tests/test_gate.py src/tests/tools/tests/test_board_framework.py \
  src/tests/tools/tests/test_workflows.py src/tests/tools/tests/test_test_check.py
python3 src/tests/tools/run/project_build.py --projects all
```
