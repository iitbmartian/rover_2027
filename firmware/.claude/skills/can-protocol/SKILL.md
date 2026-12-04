---
name: can-protocol
description: Keep CAN ids, message types and frame layouts the same in the board firmware and in the ROS configuration. Use this whenever a CAN frame, node id, scale, period or heartbeat is added, changed or doubted, on either side, or when a board's data is ignored or wrong.
---

# can-protocol

The bus id is `node << id_shift | type`. The ROS side is set in YAML:

| What | File |
|---|---|
| boards, node ids, what may be sent, safe frames | `src/hardware/rover_can/config/can_bus.yaml` |
| frames sent to the boards, with the wheel heartbeat | `src/hardware/rover_actuators/config/wheels.yaml`, `arm.yaml` |
| frames the boards send | `src/hardware/rover_sensors/config/wheels.yaml`, `arm.yaml` |
| scales shared by targets | `src/interfaces/rover_description/config/rover_motors.yaml` |

## Steps
1. `python3 firmware/.claude/skills/can-protocol/scripts/can_ids.py firmware/stm32` lists each project's node and
   message ids and what disagrees with `can_bus.yaml`.
2. For each frame compare by hand, from the code that packs or reads the bytes: length, byte order, signed or not,
   scale and unit, who sends it, how often, and what happens when it stops.
3. Write the differences as a table: frame, firmware, ROS side, which one should change.
4. Change both sides in one go, or say which side is left. Values change in YAML, not in ROS code.
5. Add or update a test with example bytes taken from the firmware's own packing code.
6. Prove it on the virtual bus (`vcan0`) with a fake board that behaves like the firmware.

A board on the rover is only trusted after its frames were seen with `candump`.
