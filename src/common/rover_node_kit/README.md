# rover_node_kit

Code shared by the rover's nodes, so every target behaves the same. An input that is not finite never becomes a
command, setpoints beyond `RoverValues.plausible_limits()` are left out the same way, and a time in the future is
not fresh.

| To change | Look in |
|---|---|
| how a node runs and stops on SIGINT or SIGTERM | `node/runner.py` (`NodeProcess`) |
| how parameters are read, checked and required | `node/parameters.py` (`NodeParameters`, `RequiredSettings`) |
| topic names and QoS profiles | `node/topic_names.py`, `node/qos.py` |
| which parameter files a launch file refuses | `launch/settings_files.py` |
| the arguments `params`, `late_params`, `names` and `use_sim_time` of a package launch file | `launch/node_settings.py` (`NodeSettings`) |
| the launch file of one drive adapter node | `launch/adapter_launch.py` (`AdapterLaunch`) |
| how a node follows `safety/estop`, and its `estop_timeout` | `safety/estop_follower.py` |
| how a node asks the e-stop service, without blocking | `safety/estop_client.py` (`EstopClient`) |
| when an input counts as old | `safety/freshness.py` |
| which wheel boards a fresh `can/health` reports healthy | `safety/board_health.py` (`BoardHealthReports`) |
| wheel names and order, shared motor and limit values, clamp | `values/` |

Wheel feedback and joint names are in [rover_drive_adapter](../../controls/mobility/rover_drive_adapter/README.md).

## Run

```bash
rover build rover_node_kit
rover test rover_node_kit
```
