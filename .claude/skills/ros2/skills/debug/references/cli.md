# Command line tools

Source `/opt/ros/jazzy/setup.bash` and then the workspace's `install/setup.bash`. `ros2 <command> -h` lists the
options.

## Read the graph

| Question | Command |
|---|---|
| which nodes | `ros2 node list` |
| what one node uses | `ros2 node info /name` |
| which topics, with types | `ros2 topic list -t` |
| who publishes and subscribes, with QoS | `ros2 topic info -v /topic` |
| one message | `ros2 topic echo --once /topic` |
| one field | `ros2 topic echo --field <field> /topic` |
| best effort data | `ros2 topic echo --qos-reliability best_effort /topic` |
| rate, bandwidth | `ros2 topic hz /topic`, `ros2 topic bw /topic` |
| age of stamped data | `ros2 topic delay /topic` (needs a header) |
| topics of a type | `ros2 topic find std_msgs/msg/String` |
| services | `ros2 service list -t`, `ros2 service type /name` |
| actions | `ros2 action list -t`, `ros2 action info /name` |
| a definition | `ros2 interface show <type>`, `ros2 interface proto <type>` |
| parameters | `ros2 param list /node`, `get`, `describe`, `dump /node` |
| lifecycle | `ros2 lifecycle nodes`, `get /node`, `list /node` |
| components | `ros2 component list`, `ros2 component types` |
| installed code | `ros2 pkg prefix <pkg>`, `ros2 pkg executables <pkg>` |
| launch arguments | `ros2 launch <pkg> <file> --show-args` |
| what launch would start | `ros2 launch <pkg> <file> --print` |
| setup and network warnings | `ros2 doctor`, `ros2 doctor --report` |

`topic hz` and `bw` run until Ctrl-C. In a script, use `timeout -s INT 10 ros2 topic hz /topic`.

## Commands that change the system

Each needs a person's approval first.

| Action | Command |
|---|---|
| publish | `ros2 topic pub --once /topic <type> "{...}"` (`-r 10` repeats, `-t 5` sends five) |
| call a service | `ros2 service call /name <type> "{...}"` |
| send a goal | `ros2 action send_goal --feedback /name <type> "{...}"` |
| set a parameter | `ros2 param set /node <name> <value>` |
| change lifecycle state | `ros2 lifecycle set /node configure` |
| load a component | `ros2 component load /ComponentManager <pkg> <plugin>` |
| restart the daemon | `ros2 daemon stop` (the next command starts it) |

## The daemon

A background process caches discovery for the CLI. Right after it starts, and after a change of
`ROS_DOMAIN_ID` or middleware settings, its answer can be partial or old. `--no-daemon --spin-time 5` asks the
network directly. `ros2 daemon status` and `stop` manage it.

## Logging

```bash
ros2 run <pkg> <node> --ros-args --log-level debug              # everything, including rcl internals
ros2 run <pkg> <node> --ros-args --log-level <logger>:=debug    # one logger
```

| Setting | Effect |
|---|---|
| `ROS_LOG_DIR`, else `$ROS_HOME/log`, else `~/.ros/log` | where log files go |
| `RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity} {time}] [{name}]: {message}"` | console format |
| `RCUTILS_COLORIZED_OUTPUT=1` | colour under `ros2 launch` |
| node option `enable_logger_service=True` | services to change levels at run time |

```bash
ros2 service call /node/set_logger_levels rcl_interfaces/srv/SetLoggerLevels "{levels: [{name: node, level: 10}]}"
```

Level 10 is debug, 20 info, 30 warn. Log messages are also published on `/rosout`.

## Graphical tools

`rqt_graph` (graph), `rqt_console` (logs), `rqt_plot` (values) and RViz (spatial data) come with the desktop
install (unverified here).

## Sources

- <https://docs.ros.org/en/jazzy/Concepts/Basic/About-Command-Line-Tools.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Getting-Started-With-Ros2doctor.html>
- <https://docs.ros.org/en/jazzy/Tutorials/Demos/Logging-and-logger-configuration.html>

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Changed from the
original. Checked 2026-12-07 for Jazzy.
