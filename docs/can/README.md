# CAN architecture

- [rover_can_architecture.pdf](rover_can_architecture.pdf): the design document (4 pages): overview, threads and cores, topics and
  counters, setting up the Pi, results, why there are no receive workers, failures, open items.
- [rover_can_architecture.png](rover_can_architecture.png): the overview diagram.
- `rover_can_architecture.tex`: source of the document, build with `pdflatex` (twice).

Bit rate: the Pi runs the bus at 250 kbit today and the target is 500 kbit. `bitrate` in
`src/hardware/rover_can/config/can_bus.yaml` holds the target, 500000. Set it to 250000 for the Pi until the move.

Boards: the frames of every board are listed in
`src/hardware/rover_actuators/docs/INTERFACE.md`, with what their firmware still has to change. The wheel boards
send their telemetry only every 500 ms today, too slow for the drive adapter, whose timeouts stay as they are.
The design document and diagram were drawn before the gripper board was added.

Packages: `src/hardware/rover_can` (bus driver), `src/hardware/rover_actuators` (decoders and the
drive adapters of every target). The measurements behind the numbers are not in the repository.
