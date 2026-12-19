# rover_drive_calibration

Measures what the sensors of a wheel need to be read right (zeros, signs, counts per turn, the error of the magnet)
and writes it to `configs/mobility/calibration/wheels.yaml` after a yes. `wheel_boards` of
[rover_drive_control](../rover_drive_control/README.md) loads that file on the real rover.

The node `calibrate_wheel` runs for one measurement and ends. It reads the raw values of the board and asks the Bench
for every motion, so `wheel_boards` takes no part in it:

```
hw/<w>/state ──> calibrate_wheel ──> configs/mobility/calibration/wheels.yaml
                       │
                       └─ bench/run ──> rover_bench ──> command mux of the board ──> board node
```

## Usage

The hardware and its Bench have to run (`rover up`), and the drive has to stand. One value at a time, written only
after your yes:

```bash
rover calibrate wheel fl steer sign                # runs the motor briefly, then asks which way it moved
rover calibrate wheel fl steer zero                # wheel straight and still; after the sign
rover calibrate wheel fl drive turns --turns 10    # turn the wheel by hand
rover calibrate wheel fl steer offset              # turn the steering by hand; after the sign
rover calibrate wheel fl steer backlash            # runs the motor forward, back and forward
rover calibrate wheel fl steer harmonics           # turns the steering from end to end, three times
rover calibrate wheel fl steer current --dry-run   # show the value, write nothing
```

**Warning: `sign`, `backlash` and `harmonics` move a motor.** Lift the wheels off the ground and keep the power stop in
reach. Ctrl-C stops the motor.

Start the drive again to use the new values, or set one at once:
`ros2 param set /wheel_boards calibration.fl.steer.magnet_zero 811`.

## When a motor runs

| It starts only when | It ends when |
|---|---|
| the board sends data | its time is over |
| no effort above `stop_effort` came on `mobility/effort_cmd` in the last second | a limit switch is pressed, or the steering stops turning (`harmonics`) |
| the Bench takes the run: brake released, duty within its box | the Bench ends it, such as for the brake, or the board goes silent |

A run is a chain of Bench requests of `hold` (2 s), each asked for when half of the one before is over. A calibration
that dies or loses the network stops its motor within that time.

## Where things are

| Folder | Holds |
|---|---|
| `session/` | the node `calibrate_wheel`, the dialogue, what `configs/` says of the wheel, and the file that is written |
| `runs/` | the motor through the Bench, the end of the travel, the settings of the runs |
| `samples/` | the raw samples of a board, kept in memory and recorded |
| `fits/` | samples to values: zero, current, sign, turns, offset, backlash, harmonics, and the harmonics report |

The runs are set in `configs/mobility/calibration/runs.yaml`. The samples of each run go to its `record_folder`
(`~/.ros/wheel_runs`) as `<time>_<wheel>_<motor>.csv` with a `.yaml` summary.

## The values

`wheels.yaml` keeps a `status` (verified or unverified), a date and a method beside the values of each motor. An
unverified wheel drives, and `mobility/diagnostics` warns. The fitted signs and counts per turn leave out `read_sign`
and `read_scale` of `configs/mobility/targets/real_drive.yaml`, which `wheel_boards` applies on top.

| Step | Gives | Note |
|---|---|---|
| `zero` | `magnet_zero` | the AS5600 count with the wheel straight |
| `sign` | `magnet_sign`, `quad_sign` | a sensor that counts against the motion gets -1 |
| `turns` | `quad_counts_per_turn` | |
| `current` | `current_offset` | at rest |
| `offset` | `magnet_to_quad_offset` | degrees the magnet turned further than the quadrature. A record only: the steering filter does not use it |
| `backlash` | `backlash` | degrees of play in the gears. After a turn around the filter leaves the encoder out until the motor has turned that far. This takes the magnet to sit on the output and the encoder on the motor, which nobody has confirmed: if it is wrong, the fit comes out near 0 |
| `harmonics` | `harmonic_a1` to `harmonic_b2` | AS5600 counts: the error of the magnet that repeats with every turn, such as that of a magnet off its centre. The angle at `magnet_zero` stays the same |

`harmonics` turns the steering to both ends with `duty`, `passes` and `pass_seconds`, the same for every wheel unless
the wheel has its own in `runs.yaml`. `--duty` replaces the duty once. The report (a CSV per degree, a text and a
graph) goes to `record_folder`. A fit is refused when fewer than 200 degrees were seen, when the sensors do not follow
each other or when the error does not repeat.

## Debugging

| Symptom | Look at |
|---|---|
| `bench/run is not served` | the hardware stack and its Bench: `ros2 action list` |
| `the Bench ...` or `the brake is engaged` | the reason is the Bench's own: `configs/bench/boards.yaml` holds its limits |
| `sends no data` | `ros2 topic echo hw/<w>/state` |
| `the rover is being driven` | stop the teleop; a held stick keeps `mobility/effort_cmd` up |

## Test

```bash
rover test rover_drive_calibration
```

Suites: `src/tests/unit/controls/mobility/rover_drive_calibration` (fits, dialogue, settings, the chain of Bench
requests) and `src/tests/ros2/controls/mobility/rover_drive_calibration` (the node with the real Bench and a fake
board).
