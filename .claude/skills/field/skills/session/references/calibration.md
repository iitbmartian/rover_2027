# Calibration

Each value gets a row in the record:

| Item | Value and unit | How measured | Written in (file and key) |
|---|---|---|---|

The wheel sensors of the real rover are in `configs/joints/mobility/calibration/sensors.yaml`, the steering filter in
`filter.yaml`, and how each run is made in `runs.yaml`. Measure them with two windows of `rover_joints`
([steps](../../../../../../src/hardware/joints/rover_joints/README.md#calibrate-a-wheel)):

- `rover calibrate sensors [--wheel fl|fr|bl|br]`: the steering zero first (nothing else is offered before it), then
  the signs and the steering sweep (magnet harmonics, play, coupling and gyro). Every step runs the motor through the
  Bench with the wheel lifted: the turn buttons of the zero step bring the wheel to straight ahead. The drive counts per
  turn come from the wheel firmware, 28 x 377.22 in `wheels.yaml`. Each step shows the old and new
  value, and `sensors.yaml` is written only on Save.
- `rover calibrate filter [--wheel ...]`: a rest recording gives the noise of the encoder, the magnet and the rate; a
  moving recording gives the process noise by replaying the filter with the encoder left out, so the encoder can judge
  the angle. Five sliders replay the recording live. Save writes `filter.yaml` and pushes the values to a running
  `wheel_joints`.

Until the steering zero is measured, `mobility/joint_health` reports it as unverified (a wheel far from straight and a
wrong zero look the same), and the sensor window says so. Record such a zero as "unverified" as well.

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
