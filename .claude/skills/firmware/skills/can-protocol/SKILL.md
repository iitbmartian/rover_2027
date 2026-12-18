---
name: can-protocol
description: >-
  Keeps CAN ids, frame layouts, scales and periods equal in firmware and ROS YAML. Use when a frame, node id or
  heartbeat changes, or board data is ignored or wrong.
---

# CAN: firmware and ROS agree

The id layout and the YAML files that must match the firmware are listed in
[docs/can](../../../../../docs/can/README.md#files-that-must-match-the-firmware).

1. List each project's node and message ids and what disagrees with `configs/can/boards.yaml`:
   `python3 .claude/skills/firmware/skills/can-protocol/scripts/can_ids.py firmware/stm32`
   It reads `MAKE_ARBITRATION_ID(node, type)` calls with `#define` values. Compare ids written another way by hand.
2. For each frame, compare by hand from the code that packs or reads the bytes: length, byte order, signed or
   unsigned, scale and unit. For bit fields, compare which bits each field takes (`mask`) and how far they are
   shifted: fields may share a byte.
   Then compare the sender, the period and what happens when the frame stops.
3. Write the differences as a table: frame, firmware, ROS side, which one should change.
4. Change both sides together, or say which side is still to change. ROS values change in `configs/can/boards.yaml`,
   which holds board facts only: the board node decodes and encodes with the protocol's own scaling, and signs,
   limits and timing stay in the control package.
5. Add or update a test with example bytes taken from the firmware's own packing code.
6. Prove it on the virtual bus (`vcan0`) with a fake board that behaves like the firmware
   ([ros2:hardware](../../../ros2/skills/hardware/SKILL.md)).

## Check

A virtual bus proves the ROS side against the fake. A board on the rover is trusted after a person has seen its
frames with `candump`. Until then, report it as untested on hardware.
