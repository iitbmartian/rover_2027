# colcon behind `./rover`

`./rover` sources ROS and the workspace, then calls colcon. `./rover --dry-run <command>` prints the calls.

| `./rover` | Runs |
|---|---|
| `build` | `colcon build --symlink-install` |
| `build <pkg>` | the same with `--packages-up-to <pkg> rover_tests` |
| `test` | `colcon test --packages-select rover_tests rover_test_utils`, then `colcon test-result --verbose` |
| `test <pkg>` | pytest for the `unit`, `ros` and `rostest` layers, plus the package's gtests through colcon |
| `test unit`, `test ros2` | the Python tests of that stage, then its gtests |
| `test --layer <layer>` | pytest for that layer over every package |

The pytest layers run against the built and sourced workspace, so build after changing a package.
Arguments after `--` go to colcon for `build` and for a plain `test`.

## Selecting packages

| Argument | Selects |
|---|---|
| `--packages-select a b` | exactly these |
| `--packages-up-to a` | `a` and everything it depends on |
| `--packages-above a` | `a` and everything that depends on it |
| `--packages-skip a` | all except these |
| `--packages-select-build-failed` | those that failed to build last time |
| `--packages-select-test-failures` | those with test failures last time |

After changing an interface or a C++ header, rebuild with `--packages-above` so users are rebuilt too.
`colcon list --names-only` and `colcon graph` show packages and order.

## Build options

| Need | Argument |
|---|---|
| see compiler or setup output live | `--event-handlers console_direct+` |
| debug symbols | `--cmake-args -DCMAKE_BUILD_TYPE=Debug` |
| forget cached CMake settings | `--cmake-clean-cache` |
| hide a folder from colcon | an empty `COLCON_IGNORE` file in it |

With `--symlink-install`, edits to installed Python modules, launch and config files take effect at the next
start. A new file, entry point, interface or C++ change needs a build.

## Results

```bash
colcon test --packages-select <pkg> --pytest-args -k <name>
colcon test --packages-select <pkg> --event-handlers console_cohesion+
colcon test-result --verbose
```

**`colcon test` exits 0 even when tests fail.** `colcon test-result` exits 1 and names the failures.

Logs of the last build are in `log/latest_build/<pkg>/stdout_stderr.log`.

## Stale build

| Symptom | Check | Fix |
|---|---|---|
| an outdated version runs | `ros2 pkg prefix <pkg>`, `AMENT_PREFIX_PATH` | open a new shell and source one workspace |
| deleted or renamed file still loads | `install/<pkg>` | delete `build/<pkg>` and `install/<pkg>`, rebuild |
| error after switching symlink install on or off | mixed layout | delete both folders for the package |
| new interface missing | dependants built before it | `--packages-above <pkg_with_interfaces>` |
| dependency not found | `package.xml` | add it, run `./rover setup`, rebuild |

Delete only generated folders: `build/`, `install/`, `log/` and `test-results/`.

## Sources

- <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/CLI.html>
- <https://colcon.readthedocs.io/en/released/reference/package-selection-arguments.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors; the colcon
documentation is linked and summarised in new words. Changed from the original. Checked 2026-12-07 for Jazzy.
