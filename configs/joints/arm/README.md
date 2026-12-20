# configs/joints/arm

The shoulder and the elbow of the real rover, one ODrive S1 each, as `arm_joints` of
[rover_joints](../../../src/hardware/joints/rover_joints/README.md#the-arm) reads them.

| File | Holds |
|---|---|
| `arm.yaml` | per joint: board, gear ratio, sign, angle limits, top speed, gains, speed and current limit of the ODrive. For both: timeouts, the hold before the brake takes over, the ODrive's CANSimple numbers |
| `calibration/zero.yaml` | the pose a zero is set in, and whether it is kept over a restart |
| `odrive/shoulder.json`, `odrive/elbow.json` | the stored settings of each ODrive, for a person to write over USB. No node reads them |

Every value of the two YAML files can change while the node runs (`ros2 param set /arm_joints <name> <value>`, or the
Parameters page of `rover panel`). A value changed that way is lost at the next start: write it here to keep it.

## Change the limits of a joint

The URDF gives -2.0 to 2.0 rad for the elbow, which may be wrong. Measure the safe range, then set
`joints.elbow.lower` and `joints.elbow.upper` in `arm.yaml`. The IK and the single joint runs take the limits from
`arm/joint_health`, so nothing else has to change.

## Tune the gains

`joints.<joint>.pos_gain`, `vel_gain` and `vel_integrator_gain` are the gains of the ODrive, in motor turns:
(turn/s)/turn, Nm/(turn/s) and Nm/turn. `velocity_limit` (motor turn/s) and `current_limit` (A) go with them.
`arm_joints` sends all five at every start of the axis and when one changes, so they also come back after an ODrive
restarted. They stay in its memory: nothing writes its flash.

The five values are those of the stored settings below. With `current_limit: 6.0` the node sends the 6 A that the
ODrive has anyway.

## Write the stored settings

The files are the configuration the two ODrives had, with two changes: the elbow has node id 7, and the watchdog is on
with 0.5 s. A person writes them with `odrivetool restore-config` ([odrive-s1](../../../.claude/skills/firmware/skills/odrive-s1/SKILL.md)).
Until then the arm does not stop by itself when the Raspberry Pi dies.
