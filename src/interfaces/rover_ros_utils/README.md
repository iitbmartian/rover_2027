# rover_ros_utils

Helpers shared by the rover's nodes: running a node, QoS profiles, topic names, wheel feedback, e-stop, input age and
parameters, so every target behaves the same. An input that is not finite never becomes a command, wheel feedback
and setpoints beyond `rover_config.plausible_limits()` are left out the same way, and a time in the future is not
fresh.

| Module | Use |
|---|---|
| `runner.run_node`, `run_nodes` | spin a node (or several in one process) until SIGINT or SIGTERM, `on_exit` can send a last message; `events_executor` for little CPU |
| `params.guard_parameters` | refuse values that are not finite, negative or zero where that breaks a node |
| `params.param`, `params.group`, `params.OVERRIDABLE` | declare and read, parameters under a prefix, nodes that take groups from a file |
| `topics` | topic names, joint order, JointState builders |
| `wheels` | the wheel names and their one order, a helper for a list in another order |
| `rover_config` | the shared value files of rover_description (motors, encoders, limits), read once |
| `feedback` | the wheel feedback message and its JointState mirror |
| `estop` | listening to `mobility/estop`, including one sent before the node started; the node's `estop_timeout` (s, 0 = off): that long (wall time) without a message counts as engaged |
| `ages` | input age and freshness |
| `numeric.clamp` | limit a value to a range |
| `qos.LATCHED` | for a state published only when it changes |

## Run

```bash
rover build rover_ros_utils
rover test rover_ros_utils
```
