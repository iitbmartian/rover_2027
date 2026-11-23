# Architecture

Dependencies point one way:

```
rover_msgs, src/common  <-  subsystem packages  <-  src/bringup
```

Subsystem packages talk through topics, services and actions defined in `rover_msgs`, described in
`contract/`. They never import each other. `src/bringup` is the only place that wires concrete
packages together for a machine.
