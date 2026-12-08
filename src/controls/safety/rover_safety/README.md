# rover_safety

The software e-stop. The `estop` node is the one publisher of `mobility/estop` (reliable, transient local).
Anyone asks on `mobility/estop_request`.

```mermaid
stateDiagram-v2
    [*] --> Stopped: start_stopped
    Stopped --> Released: release request, holdoff passed
    Stopped --> Stopped: stop request, or release too soon
    Released --> Stopped: stop request
    Released --> Released: release request
    classDef stop fill:#f8d7da,stroke:#c62828,color:#000
    classDef go fill:#d4edda,stroke:#2e7d32,color:#000
    class Stopped stop
    class Released go
```

- A release closer than `holdoff` (0.7 s) to the previous request is ignored, so a held key or a double click
  leaves the rover stopped. Only a request releases.
- The state is published at start, at every change and at `publish_rate` (2 Hz), on wall time.
- The rover starts stopped, also after the node restarts (the launch respawns it).
- Followers count `estop_timeout` (1.5 s) of silence as a stop (`EstopFollower` in `rover_node_kit`).
- It is a software stop over the network. It does not cut motor power.

```bash
ros2 run rover_safety estop --ros-args --params-file <share>/config/estop.yaml
ros2 topic pub --once /mobility/estop_request std_msgs/msg/Bool "{data: false}"   # release
```

Settings and topic names are in `config/estop.yaml`.
