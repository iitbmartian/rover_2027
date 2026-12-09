# Test report: core packages reorganisation

Draft, branch `core-reorg`. Go in order, each milestone after the one before it passes, and open "If it fails" on a
failure. Values are read from the code.

## Milestones

- [ ] **M1** laptop tests pass (not run)
- [ ] **M2** drive the rover in simulation with a joystick (not run)
- [ ] **M3** e-stop is safe in simulation (not run)
- [ ] **M4** CAN data seen both ways: virtual bus, then one real board (not run)
- [ ] **M5** all four wheels respond correctly off the ground (not run)
- [ ] **M6** arm responds on its bus (not run)
- [ ] **M7** drive on the ground (not run)

[Data path diagram](diagrams/core-reorg-data-flow.svg). Ubuntu commands run from the repository root after
`rover build` and `source install/setup.bash`.

## M1 laptop tests
**Needs:** Windows laptop with Docker, after `tools\rover.cmd setup`.
```powershell
py -3 src/tests/tools/local/in_jazzy.py ladder --sim
tools\rover.cmd test coverage
```
**Pass:** every rung of the summary passed (CAN rows may be skipped for `vcan0`), and 90% of changed lines ran.
<details><summary>If it fails</summary>

| Check, in order | Expected | Look at |
|---|---|---|
| the first failed rung's log | its first error | `test-results/evidence/` |
| `tools\rover.cmd test lint` | clean | the rule named |
| `tools\rover.cmd build` | every package builds | `log/latest_build/` in the container, free disk |
| `tools\rover.cmd test unit <package>`, then `ros2` | 0 failed | the test named |
</details>

## M2 drive in simulation
**Needs:** Ubuntu with a screen, a gamepad.
```bash
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=joy      # variant, then Play in Unity
```
**Pass:** the e-stop starts released. Hold LB with the sticks centred, push forward: the rover drives. Releasing LB stops it.
A steps through ackermann, crab, spot and explicit, and each moves as named.
<details><summary>If it fails: follow the command down to the wheels</summary>

Full stick in ackermann is 0.5 m/s, or 3.34 rad/s on every wheel.

| `ros2 topic echo` or command | Expected | Look at |
|---|---|---|
| `/joy` | `axes[1]` +1 forward, `buttons[4]` LB, `[1]` B, `[0]` A | `devices/xbox.yaml` of `rover_teleop` (numbers unconfirmed) |
| `/safety/estop` | false at start, 2 Hz; true after B, false after a second B | `estop` log; a second B within 0.7 s is ignored |
| `/cmd_vel_teleop` | 50 Hz while LB held, `linear.x` 0.5 | `ros2 node info /teleop_joy` |
| `/cmd_vel` | the same | `rover_bringup/config/mux.yaml` |
| `/mobility/wheel_setpoints` | last four `velocity` 3.34, 100 Hz | log `waiting for a new command`: centre the stick |
| `/mobility/state` | `state` 1 | its `reason` |
| `/mobility/effort_cmd` | -1 to 1, eight joints | `/mobility/diagnostics` |
| `/wheel_pid_controller/commands` (Gazebo) | torques, N m | `ros2 control list_controllers`: all active |
| `/unity/joint_states` (Unity) | arriving; Unity runs the loops, so `effort_cmd` is silent | `unity_endpoint` log, `127.0.0.1:10000` |
| `/mobility/wheel_feedback` | `source` 2 Gazebo or 3 Unity, speeds follow | adapter log |
| `ros2 topic hz /clock` (Gazebo) | arriving | simulator window and log |
</details>

## M3 e-stop is safe in simulation
**Needs:** M2. Unplug the pad for the script.
```bash
ros2 launch rover_fakes mock.launch.py input:=joy
python3 src/tests/tools/live/live_check.py mock --drive --kill
```
**Pass:** `graph: 0 problems` and 7 steps `pass`. Then in the M2 run with the pad: stick held forward, B to stop, B to
release, **the wheels stay still** until the stick is centred and pushed again. Every sender sends one zero after a
release before it moves the rover, however long after: wait a minute after B, then run
`ros2 topic pub -r 20 /cmd_vel_teleop geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.3}}}"` with the pad
untouched: the wheels stay still.

Known limits: the wait is one for the whole drive, so a zero from any sender ends it. Nav2 sends no zero, so `goal_cancel`
sends one 0.3 s after each release on `cmd_vel_nav` ([rover_nav2](../../src/autonomy/rover_nav2/README.md#e-stop)): a goal sent after a release moves at once. The arm nodes also accept a pause of
`pause_as_zero` in place of a zero. Unity `twist` mode follows `cmd_vel` and has no wait.
<details><summary>If it fails</summary>

| Do while driving | Expected | Look at |
|---|---|---|
| press B | `/safety/estop` true; setpoint speeds 0; `/mobility/state` `state` 3 | `ros2 topic info -v /safety/estop`: one publisher |
| release with the stick held | speeds stay 0, log `e-stop released, waiting for a new command` | `steering/command_gate.py` |
| keyboard teleop: release, then hold `W` | still; let go and press again: drives | the same |
| `pkill -9 -f "__node:=teleop_joy( \|$)"` | stop within about 1.5 s, `cmd_vel silent` on `/mobility/diagnostics` | `command_timeout` in `steering.yaml` |
| `pkill -9 -f "__node:=joy_node( \|$)"`, or unplug the pad | the teleop brakes after 0.5 s | `joy_timeout` |
| `pkill -9 -f "__node:=estop( \|$)"` | stop within about 2 s; it respawns released (no stop is kept) | `estop_timeout` 1.5 s |
| `pkill -STOP` the same, 5 s, then `-CONT` | stops, then stays still with the stick held | the same |
</details>

## M4 CAN data both ways
**Needs:** Ubuntu with `can-utils`. Then the Pi and one wheel board with **motor power off** (wheel firmware fixes are
required first), its `configs/` values read from the hardware, and ROS built from the same values.
```bash
# virtual bus
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
PYTHONPATH=$PWD/src/tests/support/fakes:$PYTHONPATH python3 -c "import time; from firmware_boards import FirmwareBoards; FirmwareBoards(); time.sleep(3600)" &
ros2 launch rover_bringup can_hardware.launch.py channel:=vcan0
# one real board (FR)
sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh --bus can0
ros2 launch rover_bringup can_hardware.launch.py buses:=can0 boards:=fr
```
**Pass:** on `vcan0`, then `can0`, `candump` shows `022` and `029` going out and `026` and `024` back, and
`/hw/drive/wheel_state` has `flags` 1. The real wheel turned by hand reads forward positive, and left raises `steer_angle`.
<details><summary>If it fails</summary>

| Check, in order | Expected | Look at |
|---|---|---|
| `ip -details -statistics link show can0` | 500000, `ERROR-ACTIVE`, error counters 0 | MCP2515 `oscillator`, termination, wiring |
| `candump -t d can0,020:7E0` (FL `040`, BR `060`, BL `080`) | `022` 10 Hz; `029#0000000000` every 0.2 s | `ros2 lifecycle get /can_bus`: active |
| the same, from the board | `026` 8 bytes 10 Hz; `024` 8 bytes 50 Hz | board power, node id, bit rate |
| `ros2 topic hz /can/fr/rx` | 60 Hz | `ros2 node info /can_bus` |
| `rover can status fr` | healthy (other boards stopped) | heartbeat: reply bytes 0-1 are the sum sent |
| `ros2 topic echo /hw/drive/wheel_state` | rad/s, rad, `flags` 1 | `/diagnostics` `wheel_sensor: fr` says why not ready |
| log says `flashed with another configuration` | reply bytes 4-5 equal `ros2 param get /wheel_sensor config_hash.fr` | reflash or rebuild |
| `ros2 topic pub -r 20 /hw/drive/duty sensor_msgs/msg/JointState "{name: [fr_drive, fr_steer, fl_drive, fl_steer, br_drive, br_steer, bl_drive, bl_steer], effort: [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"` | `029#64000000nn`, `nn` counting; zeros on Ctrl+C | `/diagnostics` `wheel_actuator: fr` |
| a board moved to the other bus (`bus:` in `configs/can/nodes.yaml`, rebuild) | frames and health on the new bus only (`/can/can1/health`) | `rover check`, both interfaces up |
</details>

## M5 four wheels off the ground
**Warning: wheels move.** Rover on a stand, a hand on the motor power cut. The software e-stop cuts no power.

**Needs:** M4 for all four boards. First nudge each motor alone (its `boards:=` launch and M4's duty command, which
**bypasses the e-stop**): positive drives forward and steers left.
```bash
ros2 launch rover_bringup can_hardware.launch.py
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy      # then release the e-stop
```
**Pass:** each wheel drives and steers the commanded way and B stops them. Unplugging one board stops that wheel alone
while the other three keep driving, and it runs again by itself when the board is back. Each limit switch blocks
steering in its direction only.
<details><summary>If it fails</summary>

| Check, in order | Expected | Look at |
|---|---|---|
| M2 table down to `/mobility/effort_cmd` | the same values | as there |
| `rover can status` | four wheel boards healthy | M4 table |
| `/mobility/state` | `state` 1; 2 is stopped, 5 is no wheel with fresh feedback | `reason` names wheels with old feedback |
| `/hw/drive/duty` | 100 Hz; `0.05 + 0.85 x effort`, at most 0.9 | log `drive stopped: wheel board not healthy` |
| `candump can0,029:7FF` | non zero while driving | `/diagnostics` `wheel_actuator: fr` |
| `/mobility/wheel_feedback` | `source` 4, 50 Hz, four wheels, `flags` 127 | `drive_sensor` log `no source data` |
| `/mobility/wheel_odom` | `twist.linear.x` follows the command | wheel signs, `configs/boards/<wheel>.yaml` |
| unplug one board, replug | `state` stays 1, `reason` names that wheel, its duty 0 while the other three keep driving, it runs again alone | `/can/health`: `state` 2, then 3 |
| press a limit switch | `/hw/drive/limit` names that side; reverse works | `limit.swap`, `invert` in the board file |
| `sudo ip link set can0 down`, then rerun `setup_can.sh` | motors stop, run again when the bus is back | `/can/health` `connected` |
| `live_check.py real --drive --wheels-off-ground --kill`, pad unplugged | 7 steps `pass` | the step named |
</details>

## M6 arm on its bus
**Warning: the arm moves, and an ODrive is asked for closed loop as soon as the launch starts, e-stop or not.**
Support the arm. The gripper board has no command timeout of its own.

**Needs:** M3, M4; arm boards at 500 kbit/s with distinct node ids; values agreed with the arm owner; a copy of
`rover_actuators/config/arm.yaml` at `~/arm_low.yaml` with low `max_velocity`.
```bash
ros2 launch rover_bringup can_hardware.launch.py buses:=can1 arm_params:=$HOME/arm_low.yaml
ros2 run rover_safety estop --ros-args --params-file $(ros2 pkg prefix rover_safety)/share/rover_safety/config/estop.yaml
```
**Pass:** each joint moves the commanded way at a small velocity, stops on zero and on e-stop, and stays still when a
held command passes through the release.
<details><summary>If it fails</summary>

Release with `ros2 topic pub --once /safety/estop_request std_msgs/msg/Bool "{data: false}"`. Send a zero, then the
command with `-r 10`. Use velocity control: the ODrive zeros are uncalibrated.

| Check, in order | Expected | Look at |
|---|---|---|
| `rover can status --bus can1` | every board healthy | M4 table on `can1` |
| `ros2 topic echo /odrive_status` | `ready` true | `axis_error`, `axis_state` |
| `/wrist_commands rover_msgs/msg/WristCommand "{vel_l: 0.2}"` | `132#01330000` | log `command refused` |
| `/base_commands rover_msgs/msg/BaseCommand "{velocity: 0.2}"` | `112#01330000`; switches on `/ls_base` | the same |
| `/gripper_commands rover_msgs/msg/GripperCommand "{motor: 0.2}"` | `152#338000` | `/gripper_readings` streaming |
| `/arm_position_commands rover_msgs/msg/ArmCommand "{vel1: 0.1}"` | `0CD#E4B7CB3F00000000` | `max_velocity` |
| wrong direction | cut power | `rover_actuators/config/directions.yaml` |
</details>

## M7 drive on the ground
**Warning: the rover moves.** Flat clear area, one person on the pad, one on the motor power cut.

**Needs:** M5. Limits lowered:
```bash
printf '/**:\n  ros__parameters:\n    max_speed: 0.3\n    max_yaw_rate: 0.3\n    max_spin_rate: 0.3\n' > ~/slow.yaml
ros2 launch rover_bringup can_hardware.launch.py & ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy extra_params:=$HOME/slow.yaml
```
**Pass:** drives straight, turns and crabs as commanded, and stops on LB release and on B, also with the stick held
through the release.
<details><summary>If it fails</summary>

| Check, in order | Expected | Look at |
|---|---|---|
| lift the rover and repeat M5 | passes | M5 table |
| 3 m along a tape, `/mobility/wheel_odom` `pose.pose.position` | `x` near 3; record the error and drift | wheel radius, steering zero |
| wheels fighting or oscillating | steady speeds on `/mobility/wheel_feedback` | gains in `real_drive.yaml`, untuned on hardware |
| drive stops by itself | `/can/health` counters flat | `/diagnostics`, `candump -l can0` |
</details>

## Results so far

Commit 631fbc7, 2026-12-09, Windows laptop.

| Check | Result |
|---|---|
| lint: ruff, format, 10 repo rule scripts, diagram check | passed (20 diagrams, 0 problems) |
| Windows tool tests | passed |
| unit tests in the checkout | 453 passed |
| CI on the pushed head | lint and scope passed; unit had one failure in `test_data_folder`, fixed in the working tree; ros2 pending |
| full container run, live checks, CAN, hardware | waiting: Docker did not start |
