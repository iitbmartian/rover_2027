# rover_tests

The tests of every package, kept in one place, and the tools that check the simulator.

## Layout

| Folder | Content |
|---|---|
| `<package>_tests/` | the tests of `<package>`, one folder per package |
| `rover_tests/` | Python module with the stability suite and the measurement tool |
| `scripts/`, `tools/` | entry points: `stability_test.py`, `measure_rover.py`, `run_stability_suite.sh` |
| `docs/` | measurements and what they showed, `rover_gazebo_verification.md` |

The helpers the tests share are in `../rover_test_utils`.

## Run

```bash
colcon build --symlink-install
colcon test --packages-select rover_tests rover_test_utils && colcon test-result --verbose
python3 .claude/tools/run_layer.py unit --packages rover_gazebo   # one layer of one package
```

Every test file carries a layer marker: `unit`, `ros`, `rostest` or `sim`.

## Simulator checks

These need a launch file that starts Gazebo, which `rover_bringup` will provide.

```bash
ros2 run rover_tests stability_test.py --suite flat         # flat.sdf
ros2 run rover_tests stability_test.py --suite obstacle     # ledge.sdf, bars.sdf
ros2 run rover_tests run_stability_suite.sh                 # all worlds, one after another
```

## Adding tests for a package

`python3 .claude/tools/new_package.py` creates the suite with the package. For an existing package make the
folder `<package>_tests/`, add the package to the `test_depend` lines of `package.xml`, and run
`python3 .claude/tools/test_check.py` to see what the package's contents require.
