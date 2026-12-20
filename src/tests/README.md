# Tests

## Where a test lives

The tests of `src/<group>/<package>` are in `src/tests/<layer>/<group>/<package>/`.

| Folder | Marker in the file | Holds |
|---|---|---|
| `unit/` | `unit` | plain logic, files and data with no running ROS; C++ gtests of logic and CAN sockets |
| `ros2/` | `ros`, `rostest` | nodes with fake neighbours, node gtests, and launch tests with real processes |
| `sim/` | `sim` | tests that need the simulator; `sim/checks/` holds the simulator check scripts |
| `support/` | | `rover_test_utils`, `rover_tests` (builds and runs the suites), and `fakes/` |
| `tools/lint/` | | repository rules and their allow files |
| `tools/run/` | | test runners, coverage, graph watcher, package selection |
| `tools/local/` | | the checks in a Docker container |
| `tools/live/` | | `live_check.py <target>`: graph, QoS, rates and TF of a running stack against `live_stack.yaml`; `--drive` drives it through `joy` and turns the wheels |
| `tools/param_dump/` | | `param_dump.py`: dumps the parameters of each drive node per target and compares two dumps ([below](#parameter-dump)) |
| `tools/tests/` | `unit` | tests of the rules and runners |
| `tools/panel/` | `unit` | the screens of the terminal panel, run by hand: they need its environment, `~/.rover/venv` |

`ros2/system/<name>/` holds the [system checks](#system-checks) of one launch file.

A file carries one marker. A fake or helper that two files share goes in `support/fakes/`, which is on the import
path through `pytest.ini`. A suite with a `CMakeLists.txt` also has an empty `COLCON_IGNORE`, and names each C++
target `<package>_<file>` in `unit/` and `<package>_ros2_<file>` in `ros2/`.

## Commands

Run them from the repository root on Ubuntu 24.04 with ROS 2 Jazzy. Test commands need `rover build` first.

| Stage | Command | Does |
|---|---|---|
| lint | `rover test lint` or `rover check` | pre-commit hooks, ruff with the rules in `ruff.toml`, and repository rules; `--rules` for the rules alone |
| lint | `bash src/tests/tools/lint/report_lint.sh <python\|cpp\|manifests\|shell\|workflows>` | extra linters; the C++, manifest, shell and workflow linters block, the pending ruff rules report and pass |
| unit | `python3 -m pytest src/tests/tools/tests` | tests of the rules and runners |
| unit | `~/.rover/venv/bin/python -m pytest src/tests/tools/panel` | the screens of the terminal panel |
| unit | `rover test unit [package ...]` | Python and C++ unit tests |
| unit | `rover test --layer unit [package ...]` | Python unit tests |
| unit | `python3 src/tests/tools/run/gtest.py unit [--packages ...]` | C++ unit tests |
| ros2 | `rover test ros2 [package ...]` | node, launch and system tests, Python and C++ |
| ros2 | `rover test --layer ros [package ...]` | node tests |
| ros2 | `python3 src/tests/tools/run/gtest.py ros2 [--packages ...]` | C++ node tests |
| ros2 | `python3 src/tests/tools/run/run_layer.py rostest --graph` | launch tests with the node graph report |
| ros2 | `python3 src/tests/tools/run/run_layer.py system` | system checks |
| sim | `rover test sim [package ...]` | simulator tests |
| sim | `rover test sim --report` | the same, writing `test-results/sim_report.md` to attach to a pull request |
| coverage | `rover test coverage [package ...]` | merged coverage of unit and ros2 |
| all | `rover test` | every suite through `colcon test`, sim tests skipped |
| one package | `rover test <package>` | its Python tests of unit and ros2, and its C++ tests |

`gtest.py` and `run_layer.py` need `source install/setup.bash`; `rover test` sources it for you.
[tools/README.md](../../tools/README.md)
lists every option. On Windows use `tools\rover.cmd`, or for all checks
`py -3 src/tests/tools/local/in_jazzy.py ladder`.

## What a pull request runs

`python3 src/tests/tools/run/affected.py origin/main` prints the selection CI uses.

[docs/ci/selection.md](../../docs/ci/selection.md) says which packages, boards and imported firmware projects a change selects.

## What the runners enforce

- A failed test is run once more. The summary lists every retry.
- A package with tests in a layer that runs none of them fails, and so does a C++ target without results.
- With `BUS_TESTS_REQUIRED=1`, as in CI, a CAN test without `vcan0` fails. Create the bus with
  `sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0`.
- Coverage fails when under 90% of the changed Python statements ran, or when a selected package is below its
  number on `main`. Without a stored result of `main` the numbers are reported.

## What the rules require

| Rule | Requires | Exceptions |
|---|---|---|
| `test_check` | a test per package; a call of `contract_problems` and `unknown_parameters`; a test naming each launch and parameter file; markers matching folders | `tools/lint/test_check_allow.yaml` |
| `dep_lint` | imports, includes, `find_package` and launch package names listed in `package.xml`; layering | `tools/lint/dep_lint_allow.yaml` |
| `frame_check` | the rover model matches `ros2/frames.yaml`; every frame name in settings, contracts, launch files and the model is in that tree; one parent per frame, no loop, one root per target | `known_split` of a target, `other_names` |
| `interface_check` | names.yaml, contracts and system expectations agree with `ros2/system/interfaces.yaml` | `internal` names of that list |
| `configs_check` | `configs/` (read by `src/config/rover_configs`) loads (no missing or repeated value, every node has a class and a board file); node ids unique per bus, frames fit 8 bytes, fields fit their frame and type; no file name or text outside `firmware/`, `docs/plans`, `docs/test-reports` and the firmware skills names the part removed from the ROS side (`REMOVED_PART` in the script) | |
| `wiring_check` | one type per name across contracts; each subscribed topic published, or marked `source:` or `gap:` | the contract entry itself |
| `node_member_check` | no node class sets, defines or assigns on self a name that rclpy's Node uses itself (`context`, `executor`, `_clients`, `_timers` and the like) | |
| `message_check` | a message of `rover_msgs` in use only grows against `origin/main`, with old constants and defaults unchanged, and a deleted one has no user left; a branch listed under `message_check.skip_branches` of `tools/config.yaml` (today `boards-restructure/`) skips it | |
| `contract_check`, `check_lfs_pointers`, `check_file_size` | well formed contracts, real LFS files, no large files | |

## System checks

Each suite starts a launch file as real processes and compares it with the `expectations.yaml` beside it. They block.

| Suite | Launch | Needs |
|---|---|---|
| `ros2/system/mobility` | `rover_fakes` `mock.launch.py publish_odom:=true` | the workspace |
| `ros2/system/can_hardware` | `can.launch.py channel:=can0=vcan0,can1=vcan0` with `boards.launch.py` | `vcan0`; skipped without it, required in CI |

| File | Checks |
|---|---|
| `test_startup.py` | every expected node is up and no other, lifecycle nodes are active, no process exited |
| `test_wiring.py` | publishers, subscribers, services and actions: names, types and QoS; each subscriber has a publisher or is in `outside_inputs` |
| `test_data_flow.py` | rates and header stamps of the key topics |
| `test_frames.py` | the transforms of the target in `ros2/frames.yaml`: missing or disconnected frames, two publishers of one child, wrong or changing parent, stale or future stamps, moving static frames, publishers; frame names in the data |
| `test_stop.py` | a killed, hung or silent part leads to a stop and a diagnostic |

Every key of `expectations.yaml` is required. Change it with the code that changes the system, from what the code
says and a run shows. A known defect is a strict `xfail` with its reason, so the fix turns the test red until the
mark is removed. The probes are in `support/rover_test_utils/rover_test_utils/system`.

## Simulator checks

`rover_tests` installs the scripts of `sim/checks`. Measurements are in
[rover_gazebo_verification.md](sim/checks/docs/rover_gazebo_verification.md).

```bash
ros2 run rover_tests stability_test.py --suite flat      # against a running simulator
ros2 run rover_tests run_stability_suite.sh              # starts one per world and runs the suite
ros2 run rover_tests autonomy_check.py                   # against a running pipeline: drives to one goal
ros2 run rover_tests scripted_drive.py                   # against the drive stack with publish_odom:=true
ros2 run rover_tests check_wheel_feedback.py             # against the drive stack
ros2 run rover_tests estimation_check.py [seconds]       # imu/data and odometry/filtered against ground truth
```

## Parameter dump

`python3 src/tests/tools/param_dump/param_dump.py` proves that a restructure leaves every parameter of the drive
stack as it was. It holds no logic of its own for the files: the mobility launch plan, `NodeSettings`,
`PackageFiles` and `TeleopFiles` decide them.

| Command | Does |
|---|---|
| `static --out DIR [--targets mock,gazebo,unity,real,bench]` | merges the files each launch gives each drive node, the later file winning, with no ROS; one `<target>.json` per target |
| `live --out DIR --target NAME` | runs `ros2 param dump` on every running node of a started target, in the same shape; needs ROS |
| `compare BEFORE AFTER [--ignore PATTERN ...]` | lists added, removed and changed values with the file each came from; exit 0 same, 1 a difference, 2 an unreadable folder |

Nodes: `swerve_kinematics`, `wheel_controller`, `wheel_odometry`, `model_joints`, `mobility_health`, `brake`,
`twist_mux` and the teleop nodes of each input. `--ignore` takes fnmatch patterns for expected renames: a node
(`/old_name*`) or `node:parameter` (`*:use_sim_time`).

Static mode loads the launch files with stand-ins for `launch`, `launch_ros` and `ament_index_python`, and reads
config files from the source tree. It leaves out the adapters, the simulator, `robot_state_publisher` (its model
is xacro), `rover_configs` files that the build writes, and launch arguments other than their defaults; `not_dumped`
in each JSON lists the includes and nodes it skipped. Take the baseline before a change, run `static` again
after it, then `compare` the two folders. The baseline of the mobility restructure is in
`docs/plans/baselines/mobility-params-before/`. The tool has no `rover` command, since no command group
fits a script that runs on a developer machine.
