# Test report: core packages reorganisation

Draft. Every row is "not run": the code is still changing. Fill in the results, the tree id and the image from the
run itself.

## What was tested

| Item | Value |
|---|---|
| Date | not run |
| Branch | `core-reorg` |
| Commit base | not run (`1b89bf0` when this draft was written) |
| Tree id | not run |
| Machine | Windows 11 laptop, Docker; no `vcan0`, no simulator window |
| Image | not run |

## On the Windows laptop

Run from the repository root in PowerShell. `<live>` stands for this line, with the launch and the arguments of the
row:

```powershell
py -3 src/tests/tools/local/in_jazzy.py run -- bash -c "source /opt/ros/jazzy/setup.bash; source install/setup.bash; <launch> > /tmp/stack.log 2>&1 & sleep 20; python3 src/tests/tools/live/live_check.py <arguments>"
```

| Check | Command | Pass condition | Result |
|---|---|---|---|
| image and build | `tools\rover.cmd setup`, then `tools\rover.cmd build` | every package builds | not run |
| lint and rules | `tools\rover.cmd test lint` | no failure | not run |
| tool tests | `py -3 src/tests/tools/local/in_jazzy.py run -- python3 -m pytest src/tests/tools/tests` | 0 failed | not run |
| unit | `tools\rover.cmd test unit` | 0 failed; skips only for `vcan0` | not run |
| nodes, launch and system | `tools\rover.cmd test ros2` | 0 failed; `system_can_hardware` skipped for `vcan0` | not run |
| coverage | `tools\rover.cmd test coverage` | 90% of changed statements ran | not run |
| live, mock | `<live>`: `ros2 launch rover_fakes mock.launch.py input:=joy`, arguments `mock --drive --kill` | `graph: 0 problems`, 8 steps `pass`, exit 0 | not run |
| live, real adapter on fake boards | `<live>`: `ros2 launch rover_fakes bench.launch.py input:=joy`, arguments `bench --drive --kill` | the same | not run |
| Gazebo tests, headless | `tools\rover.cmd test sim --report` (needs free disk space) | 0 failed | not run |
| live, Gazebo headless | `<live>`: `ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true gui:=false input:=joy`, arguments `gazebo --drive --kill` | the same as mock | not run |

The mock and bench rows are the first runs of `live_check.py` against a stack. Its unit tests use made up data, so
treat a first failure as possibly the tool's or `live_stack.yaml`'s.

## For the reviewer

On Ubuntu 24.04 with ROS 2 Jazzy, after `tools/rover build` and `source install/setup.bash`.

**Warning: the bench and arm checks move real hardware.** A wheel or joint can injure a person or break a part.
Lift the wheels, keep people clear of the arm and keep the motor power cut in reach.

### CAN on both buses

Create the buses first:

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
sudo ip link add dev vcan1 type vcan
sudo ip link set up vcan1
```

| Check | Command | Pass condition | Result |
|---|---|---|---|
| bus tests | `BUS_TESTS_REQUIRED=1 rover test unit rover_can`, then `BUS_TESTS_REQUIRED=1 rover test ros2 rover_can rover_actuators rover_sensors` | 0 failed, no `vcan0` skip | not run |
| system check | `python3 src/tests/tools/run/run_layer.py system` | `system_can_hardware` passes with no skip | not run |
| drive bus | `ros2 launch rover_bringup can_hardware.launch.py buses:=can0 channel:=vcan0`, with `candump vcan0` | heartbeats go to nodes 1 to 4 only; `can_bus` is active | not run |
| payload bus | `ros2 launch rover_bringup can_hardware.launch.py buses:=can1 channel:=vcan1`, with `candump vcan1` | frames carry nodes 6 to 10 only; `can_bus_can1` is active | not run |

### Teleop with a real gamepad, and RViz

Check the button numbers first with `ros2 launch rover_joy joy.launch.py` and `ros2 topic echo /joy`. The numbers in
`rover_teleop/config/devices/xbox.yaml` are unconfirmed. `live_check.py --drive` publishes `joy` itself, so unplug
the pad while it runs.

| Check | Command | Pass condition | Result |
|---|---|---|---|
| Gazebo with the pad | `ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=joy` | starts stopped; B releases; LB and the left stick drive; letting LB go stops; A steps the modes; B stops | not run |
| Unity with the pad | `ros2 launch rover_bringup mobility.launch.py domain:=unity input:=joy`, then Play in Unity | the same | not run |
| Unity graph | with the stack above in `unity_control:=effort`: `python3 src/tests/tools/live/live_check.py unity` | `graph: 0 problems` | not run |
| RViz | `rviz2` beside the Gazebo run, fixed frame `odom` | the model is whole, wheels steer and turn with the command, no TF error | not run |

### Bench, wheels off the ground

Start both launches, then check:

```bash
ros2 launch rover_bringup can_hardware.launch.py
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
```

| Check | Command | Pass condition | Result |
|---|---|---|---|
| graph | `python3 src/tests/tools/live/live_check.py real` | `graph: 0 problems` | not run |
| scripted drive | `python3 src/tests/tools/live/live_check.py real --drive --wheels-off-ground` | 6 steps `pass`; each wheel turns forward | not run |
| node loss | add `--kill`; restart the stack afterwards | `kill_estop` and `kill_teleop` pass; the wheels stop | not run |
| pad | drive with the real pad | the Gazebo pad condition, on the wheels | not run |

### Arm stop

| Check | Command | Pass condition | Result |
|---|---|---|---|
| stop reaches the arm | with the bench launches and an arm command running: `ros2 topic pub --once /mobility/estop_request std_msgs/msg/Bool "{data: true}"` | every arm joint and the gripper stop and stay stopped | not run |
| stop owner lost | `pkill -9 -f "__node:=estop( \|$)"` during an arm command | the arm stops; the restarted node starts stopped | not run |

No arm control node exists yet, so the arm command is published by hand to `wrist_commands`, `base_commands`,
`gripper_commands` or `arm_position_commands`. Agree the values with the arm's owner before sending them.

## Open expected values

`src/tests/tools/live/live_stack.yaml` holds the expectations.

| Value | State |
|---|---|
| e-stop names | `mobility/estop` and `mobility/estop_request`, as in the tree; the plan renames them to `safety/` |
| `cmd_vel_teleop`, `twist_mux` | planned, absent from the tree; the check expects `teleop_joy` to publish `cmd_vel` |
| arm button | the pad mapping has none, so the script calls `mobility/arm`; `button_arm` is used once it exists |
| `mobility/state` subscriber | none in the tree |
| `wheel_feedback` rate on bench and real | unset: any data passes |
| rates on Gazebo and Unity | unset apart from `mobility/estop` |
| TF on bench, real and Unity | not judged |
| drive thresholds | 0.5 rad/s moving, 0.05 rad/s stopped, 5 s deadline: confirm on the first run |

## Not run

Everything above.

## Reproduce

The commands in the tables.
