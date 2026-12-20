# rover_joints

The joints of the real rover: the wheels, and the shoulder and elbow of the arm. For the wheels it turns what the four wheel boards report (counts, magnet angle, gyro, limit
switches) into the eight joints `fl_steer` to `br_drive`, and turns the efforts of the drive into duties for the boards.
It also holds the two calibration windows. It sits in `hardware/joints`, below `rover_drive_control` and above
`rover_can_boards`. The drive stack sees no board. A simulator takes the place of this package with its own adapter
(see [targets](../../../../docs/structure/targets.md)).

| Node or command | Does |
|---|---|
| `wheel_joints` | efforts in, duties out; board states in, `mobility/joint_states` and `mobility/joint_health` out |
| `arm_joints` | the same for the shoulder and the elbow of the arm, see [the arm](#the-arm) |
| `calibrate_sensors` | the sensor window, started by `rover calibrate sensors` |
| `calibrate_filter` | the filter window, started by `rover calibrate filter` |

Topics, types and QoS are in [`contract.yaml`](contract.yaml). All values are in
[`configs/joints/mobility`](../../../../configs/joints/mobility/README.md) and
[`configs/joints/arm`](../../../../configs/joints/arm/README.md).

## Run

```bash
ros2 launch rover_bringup hardware.launch.py     # with the buses, the boards and the Bench
ros2 launch rover_joints joints.launch.py        # wheel_joints alone, when the board nodes run already
```

It loads `wheels.yaml`, `sensors.yaml` and `filter.yaml` of `configs/joints/mobility`, then the files of `params:=`.

### Values that matter

All are parameters of `wheel_joints`, set in [`wheels.yaml`](../../../../configs/joints/mobility/wheels.yaml) and live.
`ros2 param get /wheel_joints <name>` reads one, `ros2 param set` changes it.

| Parameter | Meaning |
|---|---|
| `effort_timeout` (0.25 s) | no effort for this long: zero duty to every board |
| `source_timeout` (0.15 s) | no data of a wheel for this long: its samples are dropped and its wheel angle holds |
| `require_health`, `health_timeout` (2.0 s) | a wheel counts and is commanded only while `hw/<w>/health` says ready and is younger than this |
| `limit_guard` | cut the steering duty into a pressed end stop, see below |
| `max_duty`, `deadband`, `start_effort`, `stop_effort` | the duty from an effort |
| `joints.<joint>.cmd_sign`, `read_sign`, `read_scale` | the sign and scale of one joint |

## Check that it works

```bash
ros2 node list | grep wheel_joints
ros2 topic hz mobility/joint_states                          # about the rate of the boards, all four steering joints present
ros2 topic echo mobility/joint_states --once                 # fl_steer ... br_drive: position in rad, velocity in rad/s
ros2 topic echo mobility/joint_health --once --field status  # top row `joint_states`, then a row per joint, then the commands
ros2 topic echo hw/fr/state --once                           # the raw values of a board
ros2 topic echo hw/fr/health --once                          # ready, or the reason
ros2 topic echo hw/fr/controls_command                       # the duties sent to a board
```

The top row says `published`, or `not published: fl_steer magnet_missing, ...` with the steering joints that held it
back. Every joint row has the keys `reason`, `words`, `angle`, `speed`, `age`, `reasons`, `limit1`, `limit2` and, when
the node cuts a duty, `note`.

## Troubleshooting

The `reason` of a joint on `mobility/joint_health`, in the order the node looks at them. The first four are errors.

| Reason | Cause | What to do |
|---|---|---|
| `no_state` | nothing came from the board | `ros2 topic hz hw/<w>/state`; board node and bus ([rover_can_boards](../../can/rover_can_boards/README.md#debugging)) |
| `board_not_ready` | `hw/<w>/health` is not ready | its `reason` names the cause: silent, restarted, another configuration |
| `stale` | the newest data is older than `source_timeout`, or its stamp is more than `max_stamp_offset` off the node clock | busy computer or bus; the node logs `sample stamped ... dropped` |
| `magnet_missing` | the steering frame has no magnet angle | the magnet sensor of the board: wiring and distance |
| `sensors_disagree` | the magnet and the encoder moved apart by more than about 10 deg over a quarter turn, and stay so until the check starts again | a slipping encoder or a wrong sign or counts per turn: calibrate |
| `speed_implausible` | a speed above `max_joint_speed` (rad/s, `rover_motors.yaml` of `rover_description`) | the counts per turn or `read_scale` of the joint |
| `limit_pressed` (warning) | an end stop is pressed | move the wheel off it; with `limit_guard` the duty into it is cut |
| `gyro_missing` (warning) | the steering frame has no rate | the rate sensor of the board |
| `not_calibrated` (warning) | the zero and sensors of the joint are not marked verified in `sensors.yaml` | calibrate and tick the steps |

| Symptom | Cause | What to do |
|---|---|---|
| `mobility/joint_states` is silent | one of the four steering joints has an error reason | the top row names it |
| a log line `no duty sent: ...` | a duty that is not a finite number in -1 to 1 | check `wheels.yaml` (`max_duty`, signs) |
| a log line `a state of board 'x' on the topic of 'y' dropped` | the topic names of `wheels.yaml` and `configs/can/boards.yaml` differ | make them equal |
| a wheel steers the wrong way | `cmd_sign` or `read_sign` of the joint | `rover calibrate sensors`, step Signs |
| the wheel does not move though efforts arrive | its board is not ready, so no duty goes out | `hw/<w>/health` |
| a board restarted | the board says `restarted` in every report until it runs again, and `wheel_joints` counts that as one restart, on the first report | none: its counters start again, and the position and the turn stay; the sensor agreement check starts over |
| a wheel stays still after a restart parameter changed | zeros go out until a zero effort arrives | the controls send one when the command is at rest |

## What `wheel_joints` does

- Counts per turn are `encoder_counts_per_motor_turn x gear_ratio`, unless `sensors.yaml` holds a measured value.
- Speeds come from the unwrapped counts (`common/count_unwrap.py`), never from the board's own speed.
- The drive speed of the two boards that report it is an average weighted by the board time that passed, not by the
  number of frames (`wheels/drive/speed_average.py`).
- A position is never averaged: the steering angle is one filtered value per wheel (`wheels/steering/steer_filter.py`:
  magnet, encoder and gyro in a two-state Kalman filter with a play band).
- The steering angle is continuous (`continuous_angle.py`): it goes past 180 deg as 190 deg and does not wrap to
  -170 deg. A wrapped angle makes the controller turn the other way and drive the wheel into its end stop. A short
  dropout of the board or the magnet keeps the turn. A start of the node cannot know the turn and takes the angle
  within 180 deg of the front.
- `joint_states` goes out only when all four steering joints are usable, so the controller never steers on three
  wheels and a guess.
- `joint_health` goes out every cycle, with a row per joint and the reasons a joint is not usable, in a fixed order
  (`rover_drive_joints/health/joint_reasons.py`). A pressed end stop is named before the calibration warnings.
- A steering zero that was not measured is reported as unverified, because a wheel far from straight and a wrong zero
  look the same.

### End stops

The STM32 firmware already cuts the steering motor in the direction of a pressed limit switch. `LimitGuard`
(`wheels/steering/limit_guard.py`) does the same in ROS and nothing more: with `limit_guard: true` in `wheels.yaml`, a
pressed `limit1` cuts the negative steering duty and a pressed `limit2` the positive one, and the joint health row says
so. It does not stop the wheel, move it back or latch.

**This depends on each switch being wired to its own direction.** Check it once with the wheels lifted: press each switch
by hand while a small steering effort runs, and see the duty cut in `joint_health` on the matching side. If a wheel is
wired the other way, set `limit_guard: false` for it until it is rewired.

## The arm

`arm_joints` is for the two ODrive joints of the arm what `wheel_joints` is for the wheels: joint commands in, joint
states out, and no ODrive turns above it.

| Topic or service | Does |
|---|---|
| `arm/joint_cmd` in | per joint a speed in rad/s, and an angle in rad. A NaN angle: the joint turns at the speed. An angle: it goes there, the speed is the feed forward |
| `arm/joint_states` out | angles and speeds by the names of the URDF, for every joint that has its zero and fresh data |
| `arm/joint_health` out | per joint `mode`, `reason`, `zero`, `position`, `velocity`, `lower`, `upper`, `turns`, `axis_state`, `axis_error` |
| `arm/set_zero` | tells a joint the angle it stands at now |

```bash
ros2 launch rover_bringup hardware.launch.py boards:=shoulder,elbow   # with the bus and the boards
ros2 launch rover_joints arm_joints.launch.py                         # arm_joints and the model alone
ros2 topic echo arm/joint_health --once --field status
```

**Set the zero.** The encoder sits on the motor and forgets its place when the ODrive loses power. After each start of
an ODrive or of `arm_joints`, put both links straight up and call the service. Another angle can be given instead.

```bash
ros2 service call /arm/set_zero rover_msgs/srv/ArmSetZero "{}"
ros2 service call /arm/set_zero rover_msgs/srv/ArmSetZero "{joint: elbow, angle: [-1.2]}"
```

Without a zero a joint has no angle, **no angle limits**, and takes speeds only.

**What a joint does.** A command that is not zero starts the axis: gains and control mode first, then closed loop. After the last motion the
motor holds the joint for `hold_time` (3 s), then the ODrive goes idle and the mechanical brake holds it. Each command
feeds the watchdog of the ODrive, so the joint also stops when this computer dies.

| `mode` | Meaning |
|---|---|
| `rest` | idle, the mechanical brake holds |
| `starting` | on its way to closed loop |
| `velocity`, `position` | closed loop, by speed or by angle |
| `fault` | stopped for the `reason`. A zero command unlocks it: let go of the stick, or send a new goal |

| `reason` | What to do |
|---|---|
| `no zero` | set the zero |
| `the ODrive was silent, set the zero again` | no data for `restart_gap`: the ODrive may have restarted. Set the zero |
| `no new position of board ...` | `ros2 topic hz hw/<b>/state`, then the board node and the bus |
| `left closed loop ...`, `did not enter closed loop ...` | the ODrive's error is in the text: [error codes](../../../../.claude/skills/firmware/skills/odrive-s1/SKILL.md) |
| `the axis is not heard any more` | `hw/<b>/health` and the cable |
| `not following, ... rad from its target` | the joint was more than `following_error` behind for `following_time`: a blocked joint, low gains, or a wrong `sign` |
| `the position is ... rad from the joint` | the first angle of a motion has to be where the joint stands |

| Symptom | Where |
|---|---|
| a joint turns the wrong way | `joints.<joint>.sign` in `arm.yaml` |
| a joint stops too early or too late | `joints.<joint>.lower` and `upper` |
| a joint shakes or sags | the gains, [how](../../../../configs/joints/arm/README.md#tune-the-gains) |

**An encoder on the joint.** When one is fitted and set up on the ODrive: set `joints.<joint>.encoder: joint`, give the
gains and `velocity_limit` in joint turns, and, if the encoder keeps its place without power, `zero.kept: true` with
`zero.turns`. No code changes.

## Calibrate a wheel

Two windows measure what `wheel_joints` needs to know about a wheel. Run the sensor window first, then the filter
window. How the values are found is in [how the calibration finds each value](../../../../docs/structure/mobility-layers.md#how-the-calibration-finds-each-value).

| Window | Command | Sets | Needed when |
|---|---|---|---|
| Calibrate the wheel sensors | `rover calibrate sensors` | steering zero, signs, magnet error, play, gear coupling, rate sensor scale | a new rover, a board, magnet, encoder or motor swapped, a wheel that steers the wrong way, `not_calibrated` or `sensors_disagree` in `joint_health` |
| Calibrate the steering filter | `rover calibrate filter` | the five noise values of the steering filter | after the sensor window, or when the steering angle is jumpy or lags |

**The wheel moves.** Every step of the sensor window and step 2 of the filter window turn the motors through the
Bench action `bench/run`. The steering goes to both end stops, and the drive turns a little. No wheel has
to be turned by hand. Put the rover on a stand so all four wheels are off the ground. Keep hands, cables and people clear of the wheels, and keep a hand on the power cut.
**The brake is not a power cut.** Steps 1 and 3 of the filter window move no motor.

### Before you open a window

| Must run | Why | Command |
|---|---|---|
| CAN, the board nodes, the Bench and `wheel_joints` | the window reads `hw/<w>/state`, asks `bench/run` for the motion and sets the values on `wheel_joints` | on the Pi: `rover stack start input=none` (or `ros2 launch rover_bringup hardware.launch.py`) |
| The brake node, released | the Bench refuses to run while the brake is engaged, and engaging it ends every run: it is a second way to stop | started by `rover stack start`; alone: `ros2 launch rover_teleop teleop.launch.py input:=none` |
| Nobody driving | the window refuses to run for 1 s after a drive effort | use `input:=none`, no joystick |
| A built workspace and a screen | the window is Qt | the laptop (Linux) or a Pi with a display; `tools\rover.cmd` on Windows has no window |

Check that the wheel's board is alive before you start:

```bash
ros2 topic hz hw/fr/state                  # the board of the wheel, about 100 Hz
ros2 topic echo hw/fr/health --once        # ready
ros2 action list | grep bench              # /bench/run
ros2 topic echo safety/brake --once        # data: false
```

### Open a window

On the laptop, in the rover's domain, from the repository root:

```bash
export ROS_DOMAIN_ID=10                    # the same on the Pi and the laptop
rover calibrate sensors --wheel fr         # --wheel fl|fr|bl|br, default fl
rover calibrate filter --wheel fr
```

The direct form is `ros2 run rover_joints calibrate_sensors --configs <repo>/configs --wheel fr`, and
`calibrate_filter` the same. `rover calibrate` stops with `build first: rover build` when the workspace is not built.

The window reads the three files of [`configs/joints/mobility`](../../../../configs/joints/mobility/README.md) at the
start, and `configs/bench/boards.yaml` for the name of the Bench action. **It writes the files of the checkout it
was started from**, and sets the values live on `wheel_joints` over ROS. On a laptop the Pi's copy of the files does not
change: copy or commit the result to the Pi before the next restart of `wheel_joints`.

### The screen

| Part | Shows |
|---|---|
| top left, `Wheel:` | a list `fl fr bl br`; the window opens on `--wheel`. Another wheel keeps its own steps and numbers. While a step runs the list does not change and the window says `a step is running: wait for it, or press stop` |
| top right, red `STOP ALL MOTORS` | stops every motor at once; the step that ran ends with an error and the line under Save says `stopped`. Closing the window stops them as well |
| left, one box per step | the title with a mark: `[ ]` to do, `[...]` running, `[x]` done, `[!]` failed; the words for the person; the buttons; the line the step ended with |
| right, the table | columns `motor`, `value`, `file now` and `found`. A value that differs from the file has a yellow background. Nothing is written until Save |
| right, below the table | the sensor window shows whether the steering zero is verified; the filter window shows the line with the error and the lag, and five sliders |
| `I checked these values on the wheel (verified)` | tick it to write `status: verified`, else `unverified` |
| `Save` | writes the file and sets the values on `wheel_joints`. It is off while a step runs and while the table is empty |
| the line under Save | the newest message |
| bottom | the live view, always on: the newest `magnet`, `steer encoder`, `gyro`, `drive encoder` and `limits`, and two plots of the last 10 s. It says `waiting for the board` until data comes. The filter window has two tabs here, `Live` and `Replay` |

While a step runs every button and Save are off. Only `STOP ALL MOTORS` works.

### Sensor window: `rover calibrate sensors`

Work from the top. The steps `2  Signs` and `3  Steering sweep` stay grey until the zero is taken. The text under
`Wheel:` on the right says `The steering zero is NOT verified: take it first...` until then.

| Step | Do | The rover does | Done when |
|---|---|---|---|
| `1  Zero`, buttons `Turn -`, `Turn +` and `Take` | Wheels off the ground. Press `<` or `>` for a small turn, `<<` or `>>` for a large one, until the wheel points straight ahead. Check it against a straight edge. Press `Take` | each turn button runs the steering at the duty in the box `Turn duty`, for 0.2 s or 1 s. The box starts at 0.2 (`turn` in `runs.yaml`) and a new value counts from the next press, for this wheel, until the window closes. On `Take` no motor: the window reads about 0.5 s of the magnet (it waits up to 3 s for samples) | `[x]` and `zero from the magnet at rest`; row `steer magnet_zero`; the right side says `Zero taken now: save it, and tick verified once the wheel was seen straight.` |
| `2  Signs`, button `Run` | Wheels off the ground. Press `Run` | the steering turns 2 s each way at duty 0.1, then the drive the same. Each run returns to where it started | `[x]` and `signs from a short run of each motor`. Rows `steer magnet_sign`, `steer quad_sign`, `drive quad_sign`; the zero is taken again for the new magnet sign |
| `3  Steering sweep`, button `Run` | Wheels off the ground, people clear. Press `Run`, wait | the steering goes to one end and back, three times, at duty 0.4, the drive still. A run ends when the steering stops for 1 s, a limit switch is pressed, or after 30 s | `[x]` and `sweep fitted`. Rows `steer harmonic_a1` to `harmonic_b2`, `backlash`, `gyro_sign`, `gyro_scale` and `drive coupling`. A report with the fit error is kept in the record folder as `<time>_<wheel>_sweep.csv` |

Then, for the wheel:

1. Look at the table. Rows with a yellow background changed against `file now`.
2. Look at the wheel: is it straight where the zero says it is? Does a small steering effort turn it the way the signs say?
3. Tick `I checked these values on the wheel (verified)` only if you did both. Press `Save`.
4. The line under Save says `written to .../sensors.yaml; set on the running wheel_joints`.
5. Choose the next wheel in the list and repeat, or close the window.

A step can be repeated. A later step replaces the row of an earlier one. Zero is stored for `steer`, signs for both motors,
coupling for the drive. The window measures no counts per turn: they are the wheel firmware's, 28 x 377.22 = 10562.16 for the
drive and 28 x 576 = 16128 for the steering, in `wheels.yaml`. A wheel that differs gets its `counts_per_turn` in
`sensors.yaml` by hand.

### Filter window: `rover calibrate filter`

Run it after the sensor window was saved, because the filter replay uses the zero and signs of `sensors.yaml`. The
steps are not locked, but `Fit` needs the first two.

| Step | Do | The rover does | Done when |
|---|---|---|---|
| `1  At rest`, button `Start` | Keep the wheel still. Do not touch the rover. Press `Start` | no motor. It reads 10 s (`rest_seconds`) and keeps `<time>_<wheel>_filter_rest.csv` in the record folder | `[x]` and `<n> samples at rest, kept in <path>`. Rows `r_encoder`, `r_magnet`, `r_rate` |
| `2  Moving`, button `Run` | Wheels off the ground, people clear. Press `Run` | the steering runs end to end and back at 0.5, 0.75 and 1.0 of duty 0.4. It keeps `<time>_<wheel>_filter_moving.csv`, then the window opens the `Replay` tab | `[x]` and `<n> samples moving, kept in <path>` |
| `3  Fit`, button `Fit` | Press `Fit`. It takes a moment | no motor. It searches `q_angle` and `q_rate` on a grid and replays the filter with the encoder left out, so the encoder judges the angle | `[x]` and `the angle without the encoder is X deg off on average, Y deg at most, Z ms behind (values of the file: ...)`. Rows `q_angle`, `q_rate` |
| `3  Fit`, button `Load recordings` | Pick the rest and the moving CSV of an earlier session, both at once, in the dialog `Pick the rest and the moving recording` | no motor. It fits again from the files; step 2 shows `taken from the file` | as `Fit` |

Then:

1. Open the `Replay` tab. It plots the filter's angle against the magnet and the encoder, and the filter's rate against the
   rate sensor. The toolbar zooms.
2. Move a slider to try a value. The five sliders are `q_angle`, `q_rate`, `r_encoder`, `r_magnet`, `r_rate` on a log
   scale. The plot and the line `angle against the encoder: ...` follow after a short pause, and the table shows the change.
3. Tick `verified` if the replay looks right on the wheel. Press `Save`. The values go to `filter.yaml` and to `wheel_joints`.

### Where the results go and how to check them

| What | Where |
|---|---|
| sensor values | `configs/joints/mobility/calibration/sensors.yaml`, `sensors.<wheel>.steer` and `.drive`, with `date`, `method` and `status` |
| filter values | `configs/joints/mobility/calibration/filter.yaml`, `steer_filter.<wheel>` |
| recordings and sweep reports | `~/rover_data/calibration` of the computer that runs the window (`record_folder` in `runs.yaml`) |
| the running node | `wheel_joints`, set live. The file is written first, so a node that is not running loses nothing: the line says `not set on the node: wheel_joints is not running` |

```bash
git diff configs/joints/mobility/calibration                      # what changed in the files
ros2 param get /wheel_joints sensors.fr.steer.magnet_zero         # the live value
ros2 param get /wheel_joints steer_filter.fr.q_rate
ros2 topic echo mobility/joint_health --once --field status       # not_calibrated is gone for a verified wheel
ros2 topic echo mobility/joint_states --once                      # the wheel straight reads angle 0
```

Do the last check by eye: put the wheel straight with the turn buttons of step 1 and read its steering angle. To undo, restore the file
(`git restore configs/joints/mobility/calibration/sensors.yaml`) and send it to the node (`rover params apply`), or
calibrate again: a new Save replaces the values. `runs.yaml` sets duties, times and the record folder; read at every run, no restart.

### Troubleshooting the windows

| Symptom or message | Cause | What to do |
|---|---|---|
| `build first: rover build` | the workspace is not built | `rover build` |
| the window does not open, or a Python error names a file and a key | `runs.yaml` or another config is wrong (`ValueError`, `KeyError`) | fix the file named; the window checks every key |
| `the motor did not run: bench/run is not served: start the hardware and its Bench` | no Bench in this domain | start `hardware.launch.py`; same `ROS_DOMAIN_ID` |
| `the motor did not run: the brake is engaged` | `safety/brake` is true | release the brake ([rover_teleop](../../../controls/teleop/rover_teleop/README.md#the-brake)) |
| `the motor did not run: the rover is being driven: stop the drive first` | an effort above `stop_effort` arrived in the last second | stop the joystick or the controls; start the stack with `input:=none` |
| `the motor did not run: fr sends no data: is its board running?` | no `hw/<w>/state` for 0.5 s | `ros2 topic hz hw/fr/state`; the board node and the bus |
| `the motor did not run: the Bench refused the run`, or another reason | the Bench ended the run | [rover_bench troubleshooting](../../rover_bench/README.md#troubleshooting) |
| `too few samples of fr: is its board running?` | zero: fewer than 50 samples in 3 s | the board node |
| a turn button of step 1 does not move the wheel, or moves it too far | the duty or the time of a press | change `Turn duty` in the window; to keep it, change `turn.duty` in `runs.yaml`. The times are `turn.small_seconds` and `turn.large_seconds` there |
| `the magnet moved less than 50 counts`, `the encoder moved less than 50 counts` | signs: the motor did not turn the sensor | raise `signs.duty` in `runs.yaml`; check the motor and the sensor cable |
| `the steering moved less than 0.05 of a turn in the sweep`, `N of 360 degrees were covered, 200 needed` | the steering is blocked or the duty too small | raise `sweep.duty`; free the wheel |
| `the wheel went all the way round, so its travel has no middle` | the steering has no end stop in reach | check the limit switches, or a wheel that turns freely |
| `the quadrature hardly moved`, `the magnet moved X times what the quadrature did` | encoder cable, or wrong counts per turn in `wheels.yaml` | check the cable and the gear values |
| `the error does not repeat` or `an error of N degrees is not believable` | the magnet error did not repeat between passes | repeat the sweep; check the magnet's distance and play |
| `the drive sent no count during the sweep` | no drive encoder count | the drive encoder cable |
| `the rate sensor sent too few values` or `read nothing while the steering turned` | no gyro in the frame | the rate sensor of the board |
| `the motor has to turn around twice, the magnet following each time` | play: too few turn arounds | repeat the sweep |
| `the magnet moved during the rest: keep the wheel still`, same for the encoder | something moved the wheel | keep still, repeat step 1 |
| `do the rest first`, `do the moving runs first` | `Fit` before steps 1 and 2 | do them, or `Load recordings` |
| `the steering encoder moved less than 1000 counts` | the moving recording is too short | raise `filter.duty` in `runs.yaml`, repeat step 2 |
| `pick the rest and the moving recording, both` | the dialog gave no file name with `_filter_rest` and `_filter_moving` | pick both CSVs together |
| `written ...; not set on the node: wheel_joints did not answer` | the node is not running or not in this domain | start it; the file is already written, so restart the node or run `rover params apply` |

Without a display or ROS the sessions, steps, saving and fits still run in tests on synthetic recordings (known noise and
known magnet error).

## Where things are

| To change | Look in |
|---|---|
| clocks, unwrap, rates and gates shared by the wheel code | `common/` |
| the node, one wheel's estimation, the board links | `wheels/` |
| the arm: the node, one joint's rules, its zero, the topics, the health | `arm/` (`arm_joints_node.py`, `arm_joint.py`, `joint_zero.py`, `arm_links.py`, `arm_health.py`) |
| the start and the stop of an ODrive axis, its gains | `arm/odrive/` |
| the drive speed | `wheels/drive/` |
| the steering filter, play, agreement check, continuous angle, end stops | `wheels/steering/` |
| live parameters and their checks | `wheels/parameters/` |
| the calibration numbers and the magnet harmonics | `calibration/` |
| the fits of the sensor window and of the filter window | `calibration/fits/`, `calibration/filter/` |
| recording, saving and running a wheel by hand | `calibration/samples/`, `calibration/session/` |
| the window base, its widgets, the ROS side and the two windows | `window/` |

## Test

```bash
rover test unit rover_joints
rover test ros2 rover_drive_control rover_fakes
```

Suites: `src/tests/unit/hardware/joints/rover_joints` (pure Python, windows offscreen where Qt exists, else skipped) and
`src/tests/ros2/controls/mobility/rover_drive_control` (`wheel_joints` with the fake boards) and
`src/tests/ros2/support/rover_fakes`.
