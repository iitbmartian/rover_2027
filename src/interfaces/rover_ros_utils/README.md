# rover_ros_utils

Helpers shared by the rover's nodes: running a node and shared QoS profiles.

| Module | Use |
|---|---|
| `runner.run_node` | spin a node until SIGINT or SIGTERM, `on_exit` can send a last message |
| `params.guard_parameters` | refuse values that are not finite, negative or zero where that breaks a node |
| `qos.LATCHED` | for a state published only when it changes |

## Run

```bash
./rover build rover_ros_utils
./rover test rover_ros_utils
```
