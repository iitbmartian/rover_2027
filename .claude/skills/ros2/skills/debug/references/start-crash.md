# Start failures, ignored settings and crashes

## It does not start

| Message or symptom | Check | Fix |
|---|---|---|
| `Package '<name>' not found` | `ros2 pkg prefix <name>`, `AMENT_PREFIX_PATH` | build it, then source `install/setup.bash` |
| `No executable found` | `ros2 pkg executables <pkg>` | add the entry point or `install(TARGETS ...)`, rebuild |
| launch file or config missing from `share/` | the install rules | add them to `setup.py` `data_files` or `install(DIRECTORY ...)` |
| `Couldn't parse params file` | path and YAML syntax | fix the path or file; the process aborts on this |
| Python `ModuleNotFoundError` | `package.xml` dependencies, sourced shell | add the dependency, run `tools/rover setup`, rebuild |
| old behaviour after an edit | which workspace is sourced | rebuild; see [colcon](../../test/references/colcon.md) |

Install rules that a package commonly lacks:

```python
(os.path.join('share', package_name, 'launch'), glob('launch/*')),   # setup.py data_files
```

```cmake
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(TARGETS my_node DESTINATION lib/${PROJECT_NAME})
```

An `ament_python` package also needs `setup.cfg` to put scripts in `lib/<package>`.

## A parameter is ignored

A YAML key that matches no node is skipped silently: its parameter stays unset, and the node stops and names it.

```yaml
my_node:              # the node name as it runs, including a rename by launch
  ros__parameters:    # two underscores
    rate: 20.0
/**:                  # every node in every namespace
  ros__parameters:
    use_sim_time: true
```

1. `ros2 node list` for the real name and namespace.
2. `ros2 param get /node <name>` for the value in use.
3. Check that the code declares the parameter and reads it after declaring.
4. Check the order of sources in the launch file: the last one wins ([launch](../../nodes/references/launch.md)).
5. A value read once in the constructor ignores a later `param set`.

`*` matches one name token and `**` any number. Partial patterns such as `drive*` are unsupported.

## A lifecycle node stays inactive

```bash
ros2 lifecycle get /node       # unconfigured, inactive, active or finalized
ros2 lifecycle list /node      # transitions available now
```

Find who should drive the transitions: the launch file, a manager node or autostart. A failed `configure` leaves
the node unconfigured; its log holds the reason. See
[lifecycle](../../nodes/references/lifecycle-composition.md).

## Crash

Read the log for the first error, then get a backtrace.

```bash
colcon build --symlink-install --packages-up-to <pkg> --cmake-args -DCMAKE_BUILD_TYPE=Debug
ros2 run --prefix 'gdb -ex run --args' <pkg> <node> --ros-args ...
```

At the `(gdb)` prompt type `backtrace` and follow it to the first line of project code. In a launch file, set
`prefix=['gdb -ex run --args']` on the node, or run that node alone with the same parameters (both unverified
here). A component crash takes the whole container, so load the suspect into its own container.

For Python, the traceback is the backtrace. A Python process that aborts without one points to a native library
or a wrong value type. An integer in a float field is accepted by the
constructor and aborts at publish with ``Assertion `PyFloat_Check(field)' failed``.

## Sources

- <https://docs.ros.org/en/jazzy/How-To-Guides/Getting-Backtraces-in-ROS-2.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/Developing-a-ROS-2-Package.html>
- <https://docs.ros.org/en/jazzy/How-To-Guides/Node-arguments.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
