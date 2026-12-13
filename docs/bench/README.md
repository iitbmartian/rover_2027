# The bench branch (`mob-dynamic-bench`): what it is for, how to use it, the plan

**Not for merging to main.** This branch is `drive-testing` (the real rover's drive code) plus the dynamic work
(CBF safety filter, ESO, slope push, autotune) plus temporary test tools. Its job is to try that dynamic stack, first in
Unity and then on one lifted wheel of the real rover, and to answer the open questions in
[`docs/hardware/drive_parameters.md`](../hardware/drive_parameters.md) section 5 with measurements. What proves itself
goes to `drive-testing` in small commits; the taps and scripts here stay behind.

## 1. What is in it beyond `drive-testing`

| What | Where | Note |
|---|---|---|
| Dynamic mode: reference filter, Smith predictor, slope push, steering ESO, slip, CBF, park supervisor | `rover_drive_control/dynamic/`, `configs/mobility/nodes/dynamic.yaml` | `control_mode: dynamic`; docs: [`mobility/dynamic.md`](../mobility/dynamic.md) |
| Autotuner for one wheel or all four | `wheels: [br]` in `configs/mobility/nodes/autotune.yaml` | asks the brake node to stop on every abort; tolerates a 1 s stall |
| Debug taps: P, I, D, feedforward, slope push, ESO push, CBF window, heat, current | `mobility/diagnostics`, only with `ROVER_DEBUG_TERMS=1` | temporary |
| Unity set up like the rover | `rover_unity/config/unity_drive.yaml`, `links/rover_bench.yaml`, `MobilityBridge.cs` | datasheet motors, the rover's gains, 20 Hz and about 0.1 s of delay |
| Unity bench scripts | `tools/unity_bench/` | section 2 |
| Real rover scripts | `tools/pi/` (`rover.sh`, `bench_gui.py`, `wheel_gui.py`, `can_wheel_gui.py`, `record_bag.py`) | section 3 |
| The plan | [`plans/2026-12-13-rover-bench-test-plan.md`](../plans/2026-12-13-rover-bench-test-plan.md) | section 4 |

## 2. Unity bench (the whole stack, with you driving)

Needs the repo's Unity project (`src/simulation/rover_unity/project`, scene `mars_1`), the F310 on the laptop, and free
disk (the project's `Library` is about 2 GB). In every terminal first:
`source ~/rover_dynamic_bench/tools/unity_bench/env.sh` (ROS domain 21, debug taps on).

1. **Stage A, autotune (nobody drives).** `tools/unity_bench/stage_a_autotune.sh`, then press Play in Unity. Unity goes into
   lockstep by itself. The run writes `~/.ros/mobility_autotune/autotune_unity_<time>.{json,yaml,npz}`.
2. **Stage B, dynamic with the joystick.** `tools/unity_bench/make_stage_b.py ~/.ros/mobility_autotune/autotune_unity_<time>`
   builds `~/unity_bench_bags/stage_b_params.yaml` (the gains that passed, the observer and filter model from the fits,
   diagnostics at 20 Hz). Then `tools/unity_bench/stage_b_dynamic.sh ~/unity_bench_bags/stage_b_params.yaml` and Play.
3. **Record and look.** `tools/unity_bench/record.sh <name>` (loop topics only: not `-a`, Unity's camera images fill the
   disk). `tools/unity_bench/bridge.sh` and the dashboard at `http://127.0.0.1:5173/?bridge=ws://127.0.0.1:8766`, screen F6
   (Tuning). Graphs: `tools/unity_bench/plot_bag.py <bag folder>`.

Known limits: the editor runs at about 0.5x real time at 10 fps. Unity's wheels resist turning more than the rover's, so
its steering motor gets `steerTorqueScale` 2.5 (same no load speed). The heat model's ratings are estimates, and the
current it uses is computed, not measured.

## 3. The real rover (one lifted wheel)

The Pi is `freshie2@192.168.69.102`, ROS domain 10, the checkout `~/rover_2027_main`, the script `~/rover.sh`:
`start boards` (CAN, actuators, sensors: direct efforts, no mobility), `start loops`, `start full`, `status`, `brake`,
`record [name]`, `unrecord`, `stop`. Bring `can0` up first with `sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh`.
Direct efforts without mobility: `tools/pi/bench_gui.py --pi freshie2@192.168.69.102 --max-duty 0.4 --wheels <lifted wheels>`
(laptop in domain 10, or on the Pi). Mobility with the joystick on the laptop: on the Pi
`ros2 launch rover_bringup mobility.launch.py domain:=real can:=false input:=none extra_params:=$HOME/health_off.yaml`
(`require_health: false`) and then the brake; on the laptop `ros2 launch rover_teleop teleop.launch.py input:=joy`. Start on
the gamepad releases the brake. The dashboard (read only) is a `foxglove_bridge` on the laptop in domain 10, port 8765.

Rules, from the plan: the wheel is lifted; a drive motor with power and a speed reading of 0 can burn; the brake on the
rover cuts all effort (`brake_hold: false`), it does not hold; the user drives and Claude only listens and reports.

## 4. The plan (gates, in order)

One wheel (the most complete one on the day, mostly `br`), lifted. Details and pass criteria are in the plan file.

| Gate | Question | State |
|---|---|---|
| A | Rig and wheel: free, power can be cut, brake zeroes the duty on the wire | A1, A2, A5 done |
| B | Board and link: hash, rate, controller runs with one wheel, feedback delay, why boards flip unhealthy | B1, B2 done |
| C | Signs and calibration: duty sign, encoder sign, steering zero and stops, counts per turn | open |
| D | Speed measurement: noise at rest, steady at constant duty, the +-2.3 rad/s bursts, filter | open |
| E | Effort against motion: breakaway duty (the drive deadband 0.1 is a placeholder), `kv`, steering rate | open |
| F | The classic loop on the wheel with `real_drive.yaml` gains, measured loop delay | open |
| G | The autotuner on the wheel, `apply: false` | open |
| H | ESO and CBF on the same wheel | open |

What the data already says (12 Dec), and the decisions, are in the plan's sections 1 and 5.

## 5. Open findings so far

- Unity run (14 Dec): the slope estimator started on a landing sample and stayed 30 degrees off (fixed: it starts on a calm
  sample only, not yet re-run); the CBF raised its overload alarm on the climbing wheel before the rover tipped, and there
  is no tip-over rule; the steering ESO works only on steering (the drive observer is off).
- The wheel boards drop in and out on CAN (which board changes), the `br` steering sensor sends only about 5 Hz at times and
  trips the steering range cut. These are wiring and power checks.
- Heat and current ratings (`i_cont` 11 A, `i_peak` 30 A, `tau_th` 60 s) are from the datasheet and a guess. The boards'
  current scale is not filled in, so the CBF uses a computed current.

## 6. The heat model, and every number that is a placeholder

**How the CBF's heat works** (`dynamic/safety/motor_heat.py`). It is a model, not a thermometer. Per motor, every tick:
the current is computed from the duty and the joint speed, `I = (duty * V_bus - ke * G * w) / R` (or taken from the board
when its current scale is filled in and `use_measured` is on); the heat `h` follows `dh/dt = ((I / i_cont)^2 - h) / tau_th`.
`h` has no unit: **1 means the motor sits at the temperature it reaches carrying `i_cont` for a long time**, 0 is cold.
The allowed current is `i_cont * sqrt(h + (i_peak/i_cont)^2 * (1 - h))`: `i_peak` when cold, `i_cont` at `h = 1`, less when
hotter. It becomes a duty window at the wheel's speed and clamps the loops' output. The model keeps its heat across a restart.

**Placeholders: values that are a guess, a datasheet number used loosely, or copied from the simulators. None is measured
on the rover.** Where each lives: `configs/mobility/`.

| Parameter | Value now | Where it comes from | How to calibrate on the rover |
|---|---|---|---|
| `guard.drive.i_cont` | 11 A | datasheet rating "11 A at 25 % on, 15 min at most"; a continuous value is lower | hold a known current on a lifted wheel in short steps, watch the case temperature |
| `guard.drive.i_peak` | 30 A | half the 60 A stall: a rule of thumb | datasheet stall current at 24 V, or the board's current at a short stall test |
| `guard.drive.tau_th` | 60 s | a guess for a motor this size | the time constant of the case temperature at a held current (or of the winding resistance) |
| `guard.steer.i_cont`, `i_peak`, `tau_th` | 2.5 A, 7.5 A, 60 s | rating from the datasheet; the rest a guess (stall about 12.6 A) | as for the drive. `steer_guard` is **off** until these are known |
| `guard.drive.b0`, `a` | 137, 26.2 | 124 N m over 0.9 kg m^2, back-EMF over the same inertia | the autotuner's drive fit (`K/tau`, `1/tau`) on the rover |
| `observer.steer.b0`, `tau` | 102, 0.016 | 1.63 rad/s per duty over a guessed tau | the autotuner's steering fit |
| `observer.drive.*` | as the guard | same | the drive observer is **off** (`parts.drive_observer`) |
| `slope_term.k_slope` | 0.319 | 107.5 kg quarter-rover weight over the stall torque | the parked calibration (`slope_calibrator`), on a real slope; it is meaningless with the wheels in the air |
| `slope_term.cg_height` | 0 m | not measured, equal load shares | measure the centre of gravity height |
| `drive_actuator.deadband` | 0.1 (per joint; global 0.05) | placeholder, `[OPEN Q3, Q22]` | gate E1/E2: the breakaway duty, each direction |
| `drive_actuator.max_duty` | 0.9 | `[OPEN Q3]` | the supply and the driver's limit |
| `wheel_controller.feedback_timeout` | 0.2 s | four periods of 20 Hz data `[OPEN Q16]` | gate B3: the measured feedback rate and gaps |
| steering `kp`, `ki`, `kd` | 2.5, 0.8, 0.05 | calculated from the datasheet and an assumed 100 ms delay, stable on the model up to 150 ms | gate F: step responses on the rover, and the measured loop delay (F2) |
| drive `kp`, `ki`, `kv` | 0.05, 0.3, 0.19 | `kv` from the no load speed; `kp`, `ki` lower than the simulators for the delay | gates E3 and F3, then the autotuner (gate G) |
| `fr_steer`, `fr_drive` gains | 1.5/0.3/0.05, 0.03/0.15 | a first try for the oscillating wheel | unknown which loop oscillates: record it |
| board current scale (`DRIVE_CURRENT_SCALE`) | 0 in the firmware | not filled in | a shunt or the supply reading, then reflash (gate E6); until then the CBF runs on the computed current |

The roll-away and traction rules have their own numbers (`w_back`, `lambda_max`, `w_stall`, ...) taken from the research
code and the Gazebo runs. `traction` is off. They are not calibrated on hardware either.
