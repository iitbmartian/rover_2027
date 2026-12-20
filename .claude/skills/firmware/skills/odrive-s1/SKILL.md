---
name: odrive-s1
description: >-
  ODrive S1 motor controller knowledge: ratings, wiring, encoders, the odrive Python package and odrivetool,
  calibration, CANSimple frames, position and velocity modes, homing, watchdog, tuning and error codes. Use when an
  ODrive is wired, configured, commanded over CAN or USB, refuses closed loop, drops its axis or reports an error.
---

# ODrive S1

One S1 drives one brushless motor (`axis0`) and closes the current, velocity and position loops itself. Over CAN it
speaks **CANSimple**. Its firmware comes from ODrive Robotics: the work here is its configuration and the host code.

## Version

The references describe firmware and Python package **0.6.11**, with differences to 0.6.12 marked. Read the version
of the device first (`odrv0.fw_version_major`, `_minor`, `_revision`, or the `Get_Version` frame): parameter names and
behaviour change between releases. Prefer the fixed releases 0.6.11-1 and 0.6.12-1. Firmware 0.6.12 can drop
heartbeats on a busy bus. Guides for the ODrive v3.x use other names (`axis.encoder`, `axis.motor.config`).

## Pick the reference

| Task | Read |
|---|---|
| ratings, power, brake resistor, connectors, CAN wiring, encoders | [hardware](references/hardware.md) |
| install the tools, find a device, configure, calibrate, save, back up | [setup](references/setup.md) |
| frames, node ids, periods, watchdog, bus load, `candump` | [can](references/can.md) |
| modes, gear ratio, zero and homing, holding a load, limits, tuning | [control](references/control.md) |
| error bits, procedure results, an axis that will not start or stops | [debugging](references/debugging.md) |

## Rules kept elsewhere

| Subject | Home |
|---|---|
| node ids, frame layouts and scales of this rover | [boards.yaml](../../../../../configs/can/boards.yaml) |
| changing a frame on both sides | [firmware:can-protocol](../can-protocol/SKILL.md) |
| who owns decoding, signs, limits and the start sequence | [boards](../../../../../docs/hardware/boards.md) |
| node structure, fakes, timeouts | [ros2:hardware](../../../ros2/skills/hardware/SKILL.md) |
| bench test run sheet | [field:session](../../../field/skills/session/SKILL.md) |

## Facts that surprise

1. **Idle is limp.** An error, `Estop`, an expired watchdog and the `IDLE` state all switch the motor off. A joint
   that carries weight then falls, unless its gearbox holds it or a mechanical brake engages.
2. **In closed loop `procedure_result` reads `BUSY` (1)** from firmware 0.6.11 on. Judge readiness by
   `axis_state == 8` and `axis_error == 0`.
3. **The heartbeat's error field keeps the last disarm reason** until `Clear_Errors`, also after the cause is gone.
4. **Position 0 is where the axis woke up**, unless a reference frame is set. The onboard encoder knows the angle
   within one motor turn and loses the number of turns at power-off.
5. **Units are turns and turn/s of the load encoder**, which is the motor shaft when the onboard encoder is used.
6. **The watchdog is fed only by `Set_Input_Pos`, `Set_Input_Vel` and `Set_Input_Torque`**, and by entering closed
   loop. A host that goes quiet while the joint holds still lets it expire.
7. **A new S1 is silent on CAN**: its node id is `0x3F`, and it sends nothing until it gets its own id.

## USB or CAN

| Link | For |
|---|---|
| USB with the `odrive` package, `odrivetool` or the web GUI | setup, calibration, tuning and fault finding on the bench |
| CAN with CANSimple | running the rover; ODrive Robotics calls it the more reliable link at run time |

Keep setup scripts apart from run-time code. One process can hold the USB link at a time.

## Steps

1. Find the firmware version, motor, encoder, gear ratio and supply from the device, the repository or the person.
2. Open the reference for the task. Take parameter paths from it or from the
   [API reference](https://docs.odriverobotics.com/v/latest/fibre_types/com_odriverobotics_ODrive.html).
3. Keep the order: limits, motor calibration, encoder calibration, save, velocity mode at low speed, then position.
4. Test host code against a fake axis that sends the frames in [can](references/can.md).

## Hardware

**Closed loop, calibration and homing turn the motor, and leaving closed loop drops a loaded joint. Either can crush a
hand. Support the joint, keep people clear and hold the power stop before any of them.** A person wires, powers,
calibrates and runs the axis.

## Check

- Parameter names match the firmware version of the device.
- The behaviour on silence, error and restart is stated for a joint under load.
- Node ids and frame layouts match `configs/can/boards.yaml`.
- Hardware behaviour is reported as untested until a person reports the result.

## Sources

[S1 datasheet](https://docs.odriverobotics.com/v/0.6.11/hardware/s1-datasheet.html),
[CAN protocol](https://docs.odriverobotics.com/v/0.6.11/manual/can-protocol.html),
[controller](https://docs.odriverobotics.com/v/0.6.11/manual/control.html),
[Python package](https://docs.odriverobotics.com/v/0.6.11/guides/python-package.html),
[changelog](https://docs.odriverobotics.com/v/latest/changelog.html).
Enum values were compared with `enums.py` of the `odrive` package 0.6.11.post1. Nothing here was run on a device.
