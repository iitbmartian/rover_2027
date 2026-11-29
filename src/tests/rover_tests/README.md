# rover_tests

The tests of every package, kept in one place, and the tools that check the simulator.

## Layout

`src/tests` mirrors `src`: the tests of `src/<group>/<package>` are in `src/tests/<group>/<package>`. This
package builds and runs them, and holds:

| Folder | Content |
|---|---|
| `rover_tests/` | Python module with the stability suite and the measurement tool |
| `launch/` | `sim.launch.py`, the simulator setup the tests use |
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

## Simulator tests

They start Gazebo, take minutes, and run only when asked. CI does not run them.

```bash
python3 .claude/tools/run_layer.py sim                          # drive check and the stability suite
ros2 launch rover_tests sim.launch.py world:=flat.sdf           # the simulator by itself
ros2 run rover_tests stability_test.py --suite flat             # against that simulator
```

## Adding tests for a package

`python3 .claude/tools/new_package.py` creates the suite with the package. For an existing package make the
folder `src/tests/<group>/<package>/`, add the package to the `test_depend` lines of `package.xml`, and run
`python3 .claude/tools/test_check.py` to see what the package's contents require.
