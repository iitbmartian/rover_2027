# rover_safety

The software e-stop. The `estop` node is the one publisher of `safety/estop` (reliable, transient local).
Anyone asks on `safety/estop_request`.

![The estop node starts stopped. A stop request stops. A release request releases only when the request before it is older than holdoff, otherwise the state stays](diagrams/estop_latch.svg)

- A release closer than `holdoff` (0.7 s) to the previous request is ignored, so a held key or a double click
  leaves the rover stopped. Only a request releases.
- The state is published at start, at every change and at `publish_rate` (2 Hz), on wall time.
- The rover starts stopped, also after the node restarts (the launch respawns it).
- Followers count `estop_timeout` (1.5 s) of silence as a stop (`EstopFollower` in `rover_node_kit`).
- It is a software stop over the network. It does not cut motor power.

```bash
ros2 run rover_safety estop --ros-args --params-file <share>/config/estop.yaml
ros2 topic pub --once /safety/estop_request std_msgs/msg/Bool "{data: false}"   # release
```

Settings and topic names are in `config/estop.yaml`.
