# rover_safety

The software e-stop. The `estop` node is the one publisher of `safety/estop` (reliable, transient local).
Anyone asks through the service `safety/estop_request` (`std_srvs/srv/SetBool`, `data` true stops, false releases)
and gets an answer: `success` false and a message when a release is refused.

![The estop node starts released. A stop request stops. A release request releases only when the request before it is older than holdoff, otherwise the state stays](diagrams/estop_latch.svg)

- A release closer than `holdoff` (0.7 s) to the previous request is refused, so a held key or a double click
  leaves the rover stopped. The answer is `success: false, message: "refused: released less than holdoff after the
  last request"`. Only a request releases.
- A client calls it with `EstopClient` of `rover_node_kit` (`stop()`, `release()`), which does not block and logs the answer.
  A stop that finds the service down is sent again on every tick until it is answered; a release is sent once.
- The state is published at start, at every change and at `publish_rate` (2 Hz), on wall time.
- The node starts released (`start_stopped: false`), also after it restarts (the launch respawns it), so a stop that
  was on when the node died is gone. After boot the rover can move on the first teleop command; the dead man button
  and the `estop_timeout` watchdog of the followers are the guards that remain.
- A deployment that wants the old behaviour sets `start_stopped: true` for `estop` in its target file (or passes
  `--ros-args -p start_stopped:=true`). The node then starts stopped, and after a restart again, until a release
  request.
- Followers count `estop_timeout` (1.5 s) of silence as a stop (`EstopFollower` in `rover_node_kit`).
- It is a software stop over the network. It does not cut motor power.

```bash
ros2 launch rover_safety safety.launch.py   # the estop node with config/estop.yaml, restarted if it dies
ros2 run rover_safety estop --ros-args --params-file <share>/config/estop.yaml
ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: false}"   # release
ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: true}"    # stop
```

## Settings

| Key in `config/estop.yaml` | Value | Meaning |
|---|---|---|
| `estop_topic`, `request_service` | `safety/estop`, `safety/estop_request` | the state topic and the service |
| `holdoff` | 0.7 s | a release this soon after the last request is refused |
| `publish_rate` | 2.0 Hz | steady publishing, besides every change |
| `start_stopped` | `false` | `true` starts with the stop on |

These three have no value in code: the node started without `config/estop.yaml` stops and names the missing key. In the
same way every node that follows `safety/estop` with a watchdog needs `estop_timeout`: the drive nodes load it from `configs/mobility/estop_timeout.yaml`, the arm nodes keep their own.

The launch file loads `configs/mobility/limits.yaml` first, then `config/estop.yaml`, then the arguments
`params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`. `rover_bringup`
`mobility.launch.py` includes it for every target.

## Test

```bash
rover test rover_safety
```

Suites: `src/tests/unit/controls/safety/rover_safety` (latch logic, launch file, single owner of the topic) and
`src/tests/ros2/controls/safety/rover_safety` (the node with fake neighbours, the launch). The latch diagram is drawn
from `diagrams/estop_latch.flow.yaml` to `diagrams/estop_latch.svg`.
