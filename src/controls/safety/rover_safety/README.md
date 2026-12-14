# rover_safety

The software brake. The `brake` node is the one publisher of `safety/brake` (reliable, transient local).
Anyone asks through the service `safety/brake_request` (`std_srvs/srv/SetBool`, `data` true stops, false releases)
and gets an answer: `success` false and a message when a release is refused.

<p align="center"><img src="diagrams/brake_latch.svg" alt="The brake node starts released. A stop request stops. A release request releases only when the request before it is older than holdoff, otherwise the state stays"></p>

- A release closer than `holdoff` (0.7 s) to the previous request is refused, so a held key or a double click
  leaves the rover stopped. The answer is `success: false, message: "refused: released less than holdoff after the
  last request"`. Only a request releases.
- A client calls it with `BrakeClient` of `rover_node_kit` (`stop()`, `release()`), which does not block and logs the answer.
  A stop that finds the service down is sent again on every tick until it is answered; a release is sent once.
- The state is published at start, at every change and at `publish_rate` (2 Hz), on wall time.
- The brake is manual only: a person engages it (joystick Start, keyboard `x`, the GUI button).
- The node starts released, also after it restarts (the launch respawns it after 1.0 s), so a brake that was on
  when the node died is gone. The rover can move on the first teleop command after boot.
- Followers (`BrakeFollower` in `rover_node_kit`) keep the last state they heard. A silent or dead `brake` node
  leaves that state as it is. Before the first message a follower counts the brake as released. The non-latching stops of
  the drive and the arm (dead man button, stale commands, board timeouts) still apply.
- It is a software stop over the network. It does not cut motor power.

```bash
ros2 launch rover_safety safety.launch.py   # the brake node with config/brake.yaml, restarted if it dies
ros2 run rover_safety brake --ros-args --params-file <share>/config/brake.yaml
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: false}"   # release
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: true}"    # stop
```

## Settings

| Key in `config/brake.yaml` | Value | Meaning |
|---|---|---|
| `brake_topic`, `request_service` | `safety/brake`, `safety/brake_request` | the state topic and the service |
| `holdoff` | 0.7 s | a release this soon after the last request is refused |
| `publish_rate` | 2.0 Hz | steady publishing, besides every change |

These have no value in code: the node started without `config/brake.yaml` stops and names the missing key.

The launch file loads `configs/mobility/limits.yaml` first, then `config/brake.yaml`, then the arguments
`params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`. `rover_bringup`
`mobility.launch.py` includes it for every target.

## Test

```bash
rover test rover_safety
```

Suites: `src/tests/unit/controls/safety/rover_safety` (latch logic, launch file, single owner of the topic) and
`src/tests/ros2/controls/safety/rover_safety` (the node with fake neighbours, the launch). The latch diagram is drawn
from `diagrams/brake_latch.flow.yaml` to `diagrams/brake_latch.svg`.
