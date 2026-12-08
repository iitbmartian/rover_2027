# rover_node_kit

Code shared by the rover's nodes, so every target behaves the same. An input that is not finite never becomes a
command, setpoints beyond `RoverValues.plausible_limits()` are left out the same way, and a time in the future is
not fresh.

| To change | Look in |
|---|---|
| how a node runs and stops on SIGINT or SIGTERM | `node/runner.py` (`NodeProcess`) |
| how parameters are read and checked | `node/parameters.py` (`NodeParameters`) |
| topic names and QoS profiles | `node/topic_names.py`, `node/qos.py` |
| which parameter files a launch file refuses | `launch/settings_files.py` |
| how a node follows `mobility/estop`, and its `estop_timeout` | `safety/estop_follower.py` |
| when an input counts as old | `safety/freshness.py` |
| wheel names and order, shared motor and limit values, clamp | `values/` |

Wheel feedback and joint names are in [rover_drive_adapter](../../controls/mobility/rover_drive_adapter/README.md).

## Run

```bash
rover build rover_node_kit
rover test rover_node_kit
```
