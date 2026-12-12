# rover_node_kit

Code shared by the rover's nodes, so every target behaves the same. It is a Python library in the `common` group: every
group may import it, it has no node and no launch file of its own, and it depends on `rover_msgs`, `rover_configs` (to find `configs/`) and `rover_description` (for the motor and footprint files). An input that
is not finite never becomes a command, setpoints beyond `RoverValues.plausible_limits()` are left out the same way, and
a time in the future is not fresh.


| To change | Look in |
|---|---|
| how a node runs and stops on SIGINT or SIGTERM | `node/runner.py` (`NodeProcess`) |
| how parameters are read, checked and required | `node/parameters.py` (`NodeParameters`, `RequiredSettings`) |
| topic names and QoS profiles | `node/topic_names.py`, `node/qos.py` |
| which parameter files a launch file refuses | `launch/settings_files.py` |
| the arguments `params`, `late_params`, `names` and `use_sim_time` of a package launch file | `launch/node_settings.py` (`NodeSettings`) |
| the launch file of one drive adapter node | `launch/adapter_launch.py` (`AdapterLaunch`) |
| the placeholder names of a package's nodes (`config/names.yaml`) and the ROS arguments that start a node in a process | `launch/names_file.py` (`NamesFile`) |
| how a node follows `safety/estop`, and its `estop_timeout` | `safety/estop_follower.py` |
| how a node asks the e-stop service, without blocking, and sends a stop again until it is answered | `safety/estop_client.py` (`EstopClient`) |
| one non-blocking service call that logs its answer (the e-stop client and the steer mode channel) | `node/service_call.py` (`ServiceCall`) |
| when an input counts as old | `safety/freshness.py` |
| which wheel boards a fresh `can/health` reports healthy | `safety/board_health.py` (`BoardHealthReports`) |
| wheel names and order, shared motor and limit values, clamp, rate limits (`Ramp`, `SlewLimiter` with its own braking rate, used by the drive, the teleop and the arm controls) | `values/` |

Wheel feedback and joint names are in [rover_drive_joints](../../controls/mobility/rover_drive_joints/README.md).

## Use

A package launch file declares the four arguments of `NodeSettings` and builds each node's parameters from them:

```python
settings = NodeSettings.read(context)
Node(..., parameters=settings.parameters(own_files), remappings=list(settings.renames))
```

A node asks the e-stop with `EstopClient(node, retry_period).stop()` or `.release()` and follows the state with
`EstopFollower`. `EstopFollower` needs `estop_timeout`, which `configs/mobility/estop_timeout.yaml` gives the drive nodes.

```bash
rover build rover_node_kit
rover test rover_node_kit
```

## Test

Suites: `src/tests/unit/common/rover_node_kit` (helpers, node parts, `NodeSettings`, parameter files, wheel values) and
`src/tests/ros2/common/rover_node_kit` (`EstopFollower`, `EstopClient`, node shutdown).
