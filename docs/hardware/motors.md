# Drive and steering motors

Where the motor numbers in
[rover_motors.yaml](../../src/description/rover_description/config/rover_motors.yaml) come from, so that anyone can
check them against the makers' data. The model there is, at the joint:

```
torque = G * kt * efficiency * (u * v_bus - ke * G * omega) / R
```

A value marked estimate is missing from the data and is to be measured on the rover.

## Drive motor

goBILDA 5303-2402-0188, Saturn planetary gearbox, then a 2:1 gear stage to the wheel.

- Page: <https://www.gobilda.com/5303-series-saturn-planetary-gear-motor-188-1-ratio-24mm-length-8mm-rex-shaft-100-rpm-3-3-5v-encoder/>
- Spec sheet: <https://www.gobilda.com/content/spec_sheets/5303-2402-0188_spec-sheet.pdf>

| At 24 V | Value |
|---|---|
| gearbox | 188:1 nominal, exactly (63/17)^4 = 188.6 |
| no load | 100 rpm, 1.3 A |
| stall | 60 A, 658 kg cm (64.5 N m) |
| rated | 118.2 kg cm at 11 A and 82 rpm, 25 % on, 15 min at most |
| encoder | 5281.1 counts per gearbox output turn |

| Model value | Working |
|---|---|
| `gear_ratio` 377.2 | 188.6 * 2 |
| `resistance` 0.4 ohm | 24 V / 60 A |
| `ke` = `kt` 0.0119 | (24 V - 1.3 A * 0.4 ohm) / (100 rpm * 188.6), in V s/rad |
| `efficiency` 0.46 | 64.5 N m / (188.6 * 0.0119 * 60 A) = 0.48 for the gearbox, times 0.96 for the 2:1 stage (estimate) |
| `max_torque` 129 N m | 2 * 64.5 N m |

Check: the fit gives 83 rpm at 11 A, and the data says 82 rpm. At the wheel: 5.3 rad/s with no load, 0.79 m/s on
the 0.15 m wheel, and about 124 N m at stall. The encoder count per wheel turn in the file, 10562, is 2 * 5281.1.

## Steering motor

Pro-Range PG36M555-19.2K, planetary 19.2:1, then a 1:30 worm on the steering axis (mechanics, 2026-12-08). The worm
does not back-drive.

- Page: <https://robu.in/product/pro-range-planetary-gear-dc-motor>, variant PG36M555-19.2K

| At 24 V | Value |
|---|---|
| speed | 468 rpm |
| rated | 72.6 N cm at 2.5 A |
| encoder | ME-37, 7 pulses per motor turn |
| stall, no load current | not published |

| Model value | Working |
|---|---|
| `gear_ratio` 576 | 19.2 * 30 |
| `ke` = `kt` 0.0255 | 24 V / (468 rpm * 19.2), taking 468 rpm as the no load speed |
| `efficiency` 0.24 | 0.726 N m / (19.2 * 0.0255 * 2.5 A) = 0.59 for the planetary, times 0.4 for the worm (estimate) |
| `resistance` 1.9 ohm | a stall current of about 12.6 A, five times rated (estimate) |
| `max_torque` 45 N m | the stall torque these values give |

At the steering axis: 1.63 rad/s with no load, about 44 N m at stall. The encoder count per steering turn in the
file, 16128, is 7 * 4 * 576.

## Still to measure

The 2:1 stage's efficiency, the worm's efficiency, the steering motor's stall current, and the bus voltage (24 V
assumed).
