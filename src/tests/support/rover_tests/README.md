# rover_tests

Builds and runs the tests of every package, and installs the simulator check scripts of `src/tests/sim/checks`. It sits
in the `tests` group, beside `rover_test_utils` (helpers) and `rover_fakes` (stand-ins for hardware). Layout and
commands are in [src/tests/README.md](../../README.md).

| Item | Holds |
|---|---|
| `CMakeLists.txt` | installs the `rover_tests` Python package and the scripts of `sim/checks/scripts` |
| `src/tests/sim/checks/scripts` | `stability_test.py`, `measure_rover.py`, `autonomy_check.py`, `scripted_drive.py`, `estimation_check.py`, `check_wheel_feedback.py` |
| `src/tests/sim/checks/run_stability_suite.sh` | starts a simulator per world and runs the stability suite |
| `src/tests/sim/checks/docs` | the measurements behind the checks, `rover_gazebo_verification.md` |

The scripts need a built workspace (`rover build`) and `source install/setup.bash`; `rover` sources it for you.

## Run

```bash
rover build rover_tests
ros2 run rover_tests stability_test.py --suite flat      # against a running simulator
ros2 run rover_tests run_stability_suite.sh              # a simulator per world
ros2 run rover_tests check_wheel_feedback.py             # against the drive stack
```

`autonomy_check.py`, `measure_rover.py`, `scripted_drive.py` and `stability_test.py` release the e-stop themselves with `EstopRelease` of
`rover_test_utils`. The code of the scripts is in `src/tests/sim/checks/rover_tests`, the Python package this one installs.

## Test

`rover test sim` runs the simulator tests; `rover test` runs every suite. The scripts are covered by
`src/tests/unit/bringup/rover_bringup/test_stability_suite_script.py` and `test_stability_targets.py`.
