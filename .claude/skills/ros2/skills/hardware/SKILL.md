---
name: hardware
description: >-
  Connects ROS 2 to hardware: SocketCAN, vcan, serial, drivers with fakes, reconnect, timeouts. Use for code
  that opens a device or talks to a board.
---

# ROS 2 and hardware

A real device can move, heat or discharge a battery. Software work uses fakes, virtual interfaces, recorded data or
the simulator. A person flashes, powers and moves real hardware.

| Task | Reference |
|---|---|
| CAN interfaces, vcan, can-utils, bus errors | [references/socketcan.md](references/socketcan.md) |
| any driver: structure, fake, reconnect, safe state, diagnostics | [references/drivers.md](references/drivers.md) |

Bus speed, identifiers and frame layouts are project facts: read them from the project's config and
[docs/can](../../../../../docs/can/README.md).

## One owner

1. One node opens each device or bus. Others reach it through topics, services or actions.
2. One node publishes commands to each actuator. Several command sources go through an arbiter first.
3. The device side enforces its own command timeout, so that a crashed computer still leads to the safe state.

## Board nodes: decode and encode only

A board on a bus gets one node per board, of the program its class names. The node is a pure codec: it decodes the
frames of its board into one state message and encodes one command message into frames, with the protocol's own
scaling, plus the board's heartbeat and the safe frame while the brake is engaged.

1. Physics and safety live in the control package: signs, deadband, limits, pacing, which motor does what, timeouts and
   the health gate. The control package sends duties already signed and scaled, and the board node passes them on.
2. A board's facts live in one file (bus, node id, class, frame layouts with their decode and encode rules, the
   firmware's own calibration), and that file is the only place for each board's topic names. A control package keeps
   its values in its own file.
3. The state and command messages follow the board's PCB (two motors, its sensors), not the mechanism it drives. A new
   board of a known class is a file entry, and a new class is a file entry plus the control node that uses it.
4. A simulator emulates the boards: it answers on the same `hw/<board>/*` topics, so the control package above it is the
   same on every target.
5. Heartbeat and health belong to the board node. The bus library keeps the health of the bus only.

The worked example is [rover_can_boards](../../../../../src/hardware/can_bus/rover_can_boards/README.md) with
[boards](../../../../../docs/hardware/boards.md).

## Fake first

1. State the protocol, the command timeout and the safe state before writing code. Ask a person when one is
   unknown.
2. Put framing, scaling and limits in plain code with unit tests ([ros2:nodes](../nodes/SKILL.md)).
3. Write the fake: a virtual bus, a pseudo terminal or a class with the device's interface.
4. Test silence, bad data and disconnect against the fake ([test:write](../../../test/skills/write/SKILL.md)).

## Bring-up order

Stop at the first step that fails. Steps 2 onward involve real hardware: a person performs them, with actuators
unloaded or wheels off the ground and the power stop in reach.

1. Fake: the full node graph runs.
2. Link only: the interface comes up and error counters stay at zero.
3. Listen only: frames or bytes decode to sensible values.
4. One harmless request, then its reply.
5. One actuator, at a small limit.
6. Fault injection: unplug the link, kill the node, and confirm the safe state each time.

## Check

- The safe state holds on start, on silence, on error and on exit.
- Each wait on the device has a timeout.
- Diagnostics report disconnected, stale and error.
- Hardware steps that were not performed are listed as unverified.
