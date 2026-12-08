# CAN architecture

- [rover_can_architecture.pdf](rover_can_architecture.pdf): the design document (4 pages): overview, threads and cores, topics and
  counters, setting up the Pi, results, why there are no receive workers, failures, open items.
- [rover_can_architecture.png](rover_can_architecture.png): the overview diagram.
- `rover_can_architecture.tex`: source of the document, build with `pdflatex` (twice).

Bit rate: the Pi runs the bus at 250 kbit today and the target is 500 kbit. `bitrate` in
`src/hardware/bus/rover_can/config/can_bus.yaml` holds the target, 500000. Set it to 250000 for the Pi until the move.

Boards: the frames of every board are listed in
`src/hardware/drive/rover_actuators/docs/INTERFACE.md`, with what their firmware still has to change. The wheel boards
send their telemetry only every 500 ms today, too slow for the drive adapter, whose timeouts stay as they are.
The design document and diagram are a dated record: drawn before the gripper board was added and before the
board nodes were split into `rover_sensors` and `rover_actuators` (they show the old package names).

Packages: `src/hardware/bus/rover_can` (bus driver), `src/hardware/drive/rover_sensors` (frames to readings),
`src/hardware/drive/rover_actuators` (commands to frames, and the drive adapters of every target). The CAN system is
started by `rover_bringup`'s `can_hardware.launch.py`. The measurements behind the numbers are not in the repository.

## Files that must match the firmware

Bus id: `node << id_shift | type`. A change to a frame, id, scale or period goes into the firmware and these files.

| What | File |
|---|---|
| boards, node ids, what may be sent, safe frames | `src/hardware/bus/rover_can/config/can_bus.yaml` |
| frames sent to the boards, with the wheel heartbeat | `src/hardware/drive/rover_actuators/config/wheels.yaml`, `arm.yaml` |
| frames the boards send | `src/hardware/drive/rover_sensors/config/wheels.yaml`, `arm.yaml` |
| scales shared by targets | `src/interfaces/rover_description/config/rover_motors.yaml` |
