# Calibration

Each value gets a row in the record:

| Item | Value and unit | How measured | Written in (file and key) |
|---|---|---|---|

The wheel sensors of the real rover are in `configs/mobility/calibration.yaml`. Measure them with
`rover calibrate wheel <wheel> steer|drive zero|current|sign|turns|offset|backlash`
([Calibrate a wheel](../../../../../../src/controls/mobility/rover_drive_control/README.md#calibrate-a-wheel)); it
shows the old and new value and writes after a yes.

Read the current value and its key from the config first. The person approves an edit to a config file. After the
edit, restart the node and repeat the measurement to confirm it.

| Quantity | Measure | Confirm |
|---|---|---|
| Sensor direction | motor power off, turn the joint by hand in its positive direction | the reading counts up |
| Motor direction | after the sensor direction, one small command | the joint moves in the positive direction |
| Zero offset | place the joint at its mechanical zero, read the raw value | the reading is zero there, also after a power cycle |
| Gear ratio, counts per turn | mark the joint, turn it a known number of turns, read the counts | a second angle reads true |
| Sensor scale | compare with an independent measure: tape, level, meter | error at two or more points |
| Limit switch | press each by hand | the matching side changes |
| Travel range | move by hand or in small steps to each end | software limits sit inside the mechanical ends |

**Warning: a motor direction and a feedback sign that disagree make a position loop run away.** The joint reaches
its mechanical end. Set the sensor direction first, lift the joint, hold the power cut, and send one small command.

A value that was looked up or assumed is recorded as "unverified" until it is measured.
