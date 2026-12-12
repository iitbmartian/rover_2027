# Bench test plan: one wheel, wheels off the ground, then autotune, CBF and ESO

Personal plan, not committed. Written 2026-12-13. Branch for the work: `mob-dynamic-bench` (worktree `~/rover_dynamic_bench`),
which is `origin/drive-testing` (9774b46) plus the 15 dynamic-mode commits. Real data of 12 Dec is in `~/rover_bags/`,
plots in `~/rover_plots/`.

## 0. Rules that come from the repo's own docs (`docs/hardware/drive_parameters.md` section 0 and 5, `configs/mobility/targets/README.md`)

1. Wheels off the ground, always. A drive motor at duty with a speed that reads 0 draws near stall current.
2. A real power switch for the motors within reach. **The brake is not a power cut.** Classic mode has no current limit.
3. Steering gains of `loops.yaml` (kp 14.7) are unstable with about 100 ms of delay. The rover uses `real_drive.yaml`
   (kp 2.5, ki 0.8, kd 0.05, 5 deg deadzone), **not yet tried on the rover**. Do not start the tuner before they are checked.
4. Tuner on the rover: `apply: false` first (identify and report only), drive identification wants the wheels on the ground,
   steering identification wants them free. Wheels in the air make the drive fit and `k_slope` meaningless: say so in the report.
5. `steer_guard` stays off until the steering current is measured. The IMU does not exist on the rover yet, so
   `slope_term` and `slip` must be off for the bench run.
6. Stop at the first sign of hunting, buzzing, heat or a smell. One person on the power switch, one on the keyboard.

## 0b. How the phases are run (decided with the user, 2026-12-13)

- **The user drives, Claude listens.** The wheel can wind up on wrong feedback or a bad calibration and go past its limit and
  break wires, so Claude never sends commands. The user gives every duty with the joystick (or the CAN GUI), as each test describes.
- **Claude is live over SSH, read-only, for each phase:** `candump`/rosbag of `can_manager`, `mobility/wheel_feedback`,
  `mobility/state`, `mobility/diagnostics` (with `ROVER_DEBUG_TERMS=1`: the P, I, D, feedforward, raw and pre-filter terms),
  `mobility/effort_cmd`, `hw/drive/duty`. Claude calls out at once: speed with the wrong sign for the duty, speed pinned at 0
  while duty is above the breakaway, an angle running to a stop, effort at +-1, a stale feedback, a board unhealthy.
  The user brakes (or cuts power) on that call, or earlier.
- **After each phase:** stop, record is copied to the laptop, plots, a short written result, and only then the next phase.
- Pi rules stay as before: no start, stop, restart, brake or edit by Claude unless asked; `rover.sh record`/`unrecord` on request.
- Already done by the user before the day (to be repeated by the user if easy): A1, A2, A5, B1, B2.
- **Plain words.** *Bench supply*: a lab power supply you set to a voltage and a current limit (say 24 V, 3 A) and use instead
  of the battery: if the motor draws more, the supply clamps it, so a stall cannot burn it, and its display shows the current.
  Optional. *Scope*: an oscilloscope, to look at the encoder A/B lines for noise. Optional: without it D5 is done by counting
  noise with the shaft held.
- **Temporary debug taps** (P/I/D terms) are in the bench branch only, off unless `ROVER_DEBUG_TERMS=1`. The branch is not merged to main.

## 1. What the 12 Dec data already says (do not re-ask these)

| Finding | Evidence |
|---|---|
| Two boards answered as br for about 40 min (code upload mistake), gone since 02:03 | `0x064` at 100 Hz, then 50 Hz |
| Drive speed read exactly 0.000 on every wheel for hours; since about 03:30 it moves on fl and br | `1212_034701_drivecheck2` |
| Measured drive speed bursts +-2.3 rad/s with random sign, uncorrelated with the effort (-0.04 to -0.09) | `1212_060711_can_mobility` |
| Drive effort sits at +-1 about 90% of the time, because the speed loop sees about 0 against +-4 rad/s | same |
| bl steering reads +-pi at rest: its zero is off by 180 deg, the loop is bang-bang on the wrap | `1212_033210_drivecheck` |
| fr steering does not move under -0.9 duty (stuck at +2.0 rad), so its drive is zeroed by `cos(error)` | `frcheck`, `frcheck2` |
| fr hash was `0xb76e`, expected `0xb76c`: the controller drops that board. Now correct | CAN reply frames |
| br steering sensor invalid for a while (`filter_fault`), valid again later | drivecheck, drivecheck3 |
| Drive current is invalid on all boards (`DRIVE_CURRENT_SCALE` is 0 in the firmware) | every recording |
| Boards flip healthy/unhealthy, CAN1 "frames could not be sent" about 33/s, so wheels lose feedback and the effort drops to 0 | rosout of the 060711 bag |
| The solver gives equal angles to all four wheels in crab through 90 deg; no front/back opposite rotation from the solver | `crab_sweep.py` on `drive-testing` |
| ESO in Gazebo: pinned at its limits (b0 102 assumed, fit says 317), and holds 0.3 duty after a stop until the error is under `hold_band` | `~/rover_plots/gz_dynamic/` |
| CBF in Gazebo with the default ratings almost never limits (30 A peak, 11 A rating); with 4 A / 12 A / 15 s it cuts up to 0.5 duty | `~/rover_plots/gz_cbf/` |

## 2. Questions to answer before the autotuner, and how (one wheel, no current data)

Pick the wheel in Q0. Everything below is for that one wheel unless it says otherwise. "Record" means a rosbag plus the raw
`can0.log` with `rover.sh record`, copied to the laptop at once.

### Gate A: the rig and the wheel

| # | Question | How to answer | Pass |
|---|---|---|---|
| A0 | Which wheel is the test wheel? | Most complete: boards up at 50 Hz, hash correct, steering angle valid and moving, drive speed valid. Today that is br or fl; decide after A1 to A4 | one wheel passes A1 to A4 |
| A1 | Is the wheel really off the ground and free? | Look. Spin by hand: steering and drive turn freely | free, no scrub |
| A2 | Can I cut motor power in under a second? | Practise it with the wheel at 0.2 duty | cut tested |
| A3 | Is there a bench supply current limit (3 A steering, 10 A drive)? | Set it, note the value | limit set, or write "none" |
| A4 | Does the brake really zero the duty on the wire? | Command 0.3 duty, engage the brake, read `0x?9` motor frames | duty frames 0 within 100 ms |

### Gate B: the board and the link

| # | Question | How | Pass |
|---|---|---|---|
| B1 | Hash, state and rate of the test board | `candump`: hash equals the repo's, state 0, 50 Hz sensors, no second sender | all hold for 5 min |
| B2 | Does the controller run with only this wheel alive (others silent)? | The state must read `running` with the others named as stale. **Open: the autotuner waits for all eight joints** (see Q-code below) | controller state `running`, other 3 wheels zero effort |
| B3 | Feedback rate, latency and jitter | From `can0.log` stamps against ROS stamps in the bag: sensor frame to `joint_states` delay, gaps over 100 ms | median under 100 ms, no gap over 200 ms for 5 min |
| B4 | Why do boards flip unhealthy and CAN1 drop frames? | Count `can_manager` health changes per minute; check wiring, termination, bus load, Pi load average | none in 5 min |

### Gate C: signs and calibration (this is where the "drive wheel goes opposite" question is settled)

There are four signs between a command and the number you read: the board's duty sign (`configs/boards/<w>.yaml` invert,
reflash), the new `directions.yaml` `drive.invert` (no reflash, commit 1cbfc00), the board's encoder sign
(`INVERT_DRIVE_ENCODER`), and the physical meaning of "forward". Only the combination matters.

| # | Question | How | Pass |
|---|---|---|---|
| C1 | At small positive drive duty, which way does the wheel turn physically, and what sign does the encoder report? | Duty +0.2 by hand over CAN (`tools/pi/can_wheel_gui.py`, raw, no ROS), 3 s, look at the wheel (mark it with tape), read the sign of the speed | physical forward equals positive speed |
| C2 | Does the speed sign follow the duty sign? | Repeat at -0.2 | both signs match |
| C3 | If they disagree: which sign flips it? | Encoder wrong: flip `INVERT_DRIVE_ENCODER` (reflash). Motor wrong: `directions.yaml drive.invert` (no reflash) | corrected |
| C4 | Steering: positive duty turns which way, and does the angle increase? | Same, with duty +0.2 on steering, tape pointer, read the angle | angle rises when the wheel turns toward positive |
| C5 | Steering zero: with the wheel physically straight, what is the raw angle? | Read it, compare with `STEER_ZERO` in `board_config.h`; bl reads +-pi, fr reads 2.0 | straight reads 0 +-0.02 rad (or the offset is entered) |
| C6 | Steering range and limit switches: where are the stops, do the limit bits fire? | Move by hand to each stop, read reply state bits 1 and 2 | stops at +-pi/2 or as built |
| C7 | Counts per wheel turn | Turn the wheel exactly 1 rev by hand, count the integral of the speed, or read the counter | 10 562 +-2% (28 x 377.22) or the measured value |

### Gate D: the speed measurement (the "bouncing velocity")

| # | Question | How | Pass |
|---|---|---|---|
| D1 | At rest, does the speed read 0 and stay 0? | Record 30 s, wheel still | zero or under 1 count/sample noise |
| D2 | At constant duty (0.2, 0.3, 0.5), is the speed one-signed and steady? | 10 s each, both signs. Plot the speed against time and its histogram | sd under 10% of the mean, no sign flips |
| D3 | Raw edge counts vs the reported speed | `tools/pi/can_wheel_gui.py` or a debug print of `TIM2` counter on the board | counts agree with speed x counts/rev |
| D4 | Is the +-2.3 rad/s burst the real no-load speed or noise? | Compare with the no-load speed at duty 0.9 (kv 0.19 predicts 5.3 rad/s at duty 1). A burst at +-2.2 for all wheels is suspicious | speed scales linearly with duty |
| D5 | Does the motor PWM couple into the encoder lines? | Scope A and B at duty 0 and 0.5 (needs a scope). Without one: compare the count noise at duty 0 against duty 0.5 with the shaft held | no extra counts at duty with the shaft held |
| D6 | What filter does the speed need? | Offline: median 3 and low pass on the recorded speed, see the lag | filtered noise under 5%, lag under 60 ms |

### Gate E: effort vs motion (no current data, so use speed and the bench supply meter)

| # | Question | How | Pass |
|---|---|---|---|
| E1 | Breakaway duty of the drive, each direction | Ramp 0 to 0.5 at 0.02/s by hand over CAN, find where the speed first exceeds 0.1 rad/s; 5 repeats | a repeatable value and a spread |
| E2 | Duty to stop (hysteresis), static vs running friction | Ramp down from 0.5 | value recorded |
| E3 | Duty to speed, steady state | Duty steps 0.1 to 0.9 held 5 s each | linear fit, `kv` from the slope, compare 0.19 |
| E4 | Steering breakaway and rate | Same on steering, with the angle as output | breakaway duty, rad/s per duty |
| E5 | Supply current vs duty | Read it on the bench supply at each step | current rises with duty, no spikes |
| E6 | Current sensor: can it be used at all? | `DRIVE_CURRENT_SCALE` is 0: fill it in from a shunt or the supply reading, reflash | otherwise the CBF runs on the model only: `current_source: model` |

The answer to E1 is what the **joystick "jump to 0.2"** needs. **Decided (user, 2026-12-13): use the actuator `deadband`**
(`drive_actuator.deadband` in `configs/mobility/targets/real_drive.yaml`, now 0.05), not `ks` (stays 0). Set it to the measured
breakaway duty from E1 plus a small margin (0.2 is only a placeholder), per joint if drive and steering differ. The stick
ramp then runs on top as before. See the plot `~/rover_plots/joystick_mapping_deadband.png`.

### Gate F: the classic loop on the wheel (before anything dynamic)

| # | Question | How | Pass |
|---|---|---|---|
| F1 | Is the steering loop stable with `real_drive.yaml` gains? | Step 0.1, 0.2, 0.3 rad, record, count the overshoots | settles in two swings, no hunting, no heat |
| F2 | Measured loop delay | Setpoint step to first move, from the bag | under 150 ms |
| F3 | Drive loop at 1, 2, 3 rad/s steps | Same | tracks, no limit cycle |
| F4 | Does the controller saturate for the wrong reason? | Plot `t_p, t_i` terms (temporary debug topic exists on the scratch branch) | effort under 0.9 in steady state |

### Gate G: the autotuner, `apply: false`

Changes needed first: the tuner waits for fresh feedback on all eight joints and compares each wheel with the median of the
four (`consistency_tol`). A **`wheels:` parameter** (a subset, default all four) must be added, with the consistency test
switched off for one wheel. This is a code change on the new branch. Settings for the first run: `apply: false`,
`verify: false`, drive amplitudes `[0.5, 1.0]` rad/s, steering `[0.1, 0.2]` rad, `max_duration` 60 s.

| # | Question | How | Pass |
|---|---|---|---|
| G1 | Does it wait, precheck and excite without a trip? | Run, watch the status topic | phases reach `fit` |
| G2 | Is the fitted model sane? | K near 1 / kv, tau under 0.1 s, R2 over 0.8, delay near F2 | values in range, report says ACCEPT |
| G3 | Do the proposed gains agree with F1 and F3? | Compare with the hand-tuned loop | within a factor of 2 |
| G4 | Does an abort work? | Trigger it: brake during the run | zero setpoints, rollback, exit code 1 |
| G5 | What does the report show for the wheels in the air? | Read it | k_slope marked meaningless |

### Gate H: ESO and CBF on the same wheel

| # | Question | How | Pass |
|---|---|---|---|
| H1 | ESO `b0`, `tau`: from the fit, not the estimates | Put the tuner's suggestion (the Gazebo run gave b0 317) | ESO duty not pinned at the 0.3 limit |
| H2 | Does the ESO hold a bias after the move? | Step and park, 10 s | duty under 0.05 after settling, else raise `hold_band` or add decay |
| H3 | Does the ESO help against a load? | Add a hand load or a spring on the steering | smaller steady error than without |
| H4 | CBF with the model current only: does it limit when it should? | Tight ratings for the test (i_cont 2 A, i_peak 6 A, tau 15 s) and hold the wheel by hand | window narrows, effort cut, no false alarm at no load |
| H5 | CBF window vs the supply meter | Compare the guard's `current` with the supply reading | within 30% |
| H6 | `parts.slope_term: false`, `slip: false` (no IMU) | Config | confirmed in the startup log |

## 3. Order of the day

1. Paper checks (A, B1, B3) with the power off.
2. Raw CAN checks (C, D, E) with the controller stopped, `can_wheel_gui.py` only.
3. Classic loop (F).
4. Autotune with `apply: false` (G), then read the report before anything else moves.
5. ESO and CBF (H).
6. Copy every bag to the laptop and plot (section 4) before the next session.

## 4. Plots to produce for each gate

| Gate | Plots |
|---|---|
| C | duty vs measured speed sign table; steering angle vs duty sign |
| D | speed vs time at fixed duty, histogram, spectrum, count noise at duty 0 vs duty |
| E | speed vs duty, breakaway marks; supply current vs duty |
| F | setpoint vs measured, effort, the P/I/D terms (needs the debug topic), overshoot table |
| G | phases timeline, model fit vs data, gains before/after, report table |
| H | ESO estimate, ESO duty, CBF window and effort before/after, heat and current, guard state |

## 5. Decisions (status)

1. Test wheel: mostly br, but whichever is in the best state on the day (after A1 to A4).
2. Bench supply and scope: explained in 0b, answer pending.
3. `wheels:` parameter of the autotuner: done (47d80be).
4. Make the actuator `deadband` per joint, so steering and drive can differ? (it supports it: `deadband` per joint exists)
5. Temporary P/I/D debug taps: on the bench branch, off by default (`ROVER_DEBUG_TERMS=1`).
