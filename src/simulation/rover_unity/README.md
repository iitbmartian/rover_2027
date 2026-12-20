# rover_unity

The rover in Unity. This package holds the ROS side: the endpoint Unity
connects to, the drive adapter `unity_adapter` and its settings. Driving itself is `rover_drive_control`, the same stack as on every
other target (see `docs/structure/targets.md`).

| Part | Does |
|---|---|
| `unity_adapter.py` | the drive adapter: `mobility/effort_cmd` to Unity as efforts, Unity's joints to `mobility/joint_states` and `mobility/joint_health`, IMU and ground truth relayed |
| `unity_endpoint.py` | the ROS-TCP server Unity connects to, with Nagle's algorithm off |
| `launch/endpoint.launch.py` | starts the endpoint alone |
| `launch/adapter.launch.py` | starts `unity_adapter`; `rover_bringup` `joints.launch.py domain:=unity` includes it, with the robot model |

The endpoint needs ROS-TCP-Endpoint, pinned in `deps/third_party.repos` and imported by `tools/rover setup`.

## Where things are

| Task | File |
|---|---|
| the adapter node | `rover_unity/drive/unity_drive_node.py` |
| the effort array, the sensor relay, the link log | `rover_unity/drive/` |
| lockstep rules, and their ROS side | `rover_unity/lockstep/` |
| the emulated link and its sensors | `rover_unity/link/` |
| adapter settings | `config/unity_drive.yaml` |
| Unity wheel loop gains (`wheel_controller`) | `configs/mobility/parameters/unity.yaml` |
| link presets for `link:=<name>` | `config/links/<name>.yaml` |

## Run

```bash
rover build
# one terminal each
ros2 launch rover_bringup sim.launch.py sim:=unity            # the endpoint Unity connects to, the model, unity_adapter
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/unity.yaml   # the brake, the keyboard window
ros2 launch rover_bringup mobility.launch.py parameters:=unity  # the controls
# then press Play in Unity
```

The endpoint listens on `127.0.0.1:10000`. Use `ros_ip:=` to bind another address. Unity's ROS settings must point at the
same address. `rover up --sim unity` starts the same parts by their process names.

`sim.launch.py sim:=unity` takes `ros_ip`, `port`, `unity_control`, `lockstep` and `link`. The controls take the file of the
mode: [rover_bringup](../../bringup/rover_bringup/README.md#unity) lists the commands of each mode.

### Check that it works

```bash
ros2 node list | grep -E 'unity_endpoint|unity_adapter|robot_state_publisher'   # the three run
ros2 topic hz unity/joint_states                                # Unity's joints, once Unity plays
ros2 topic hz mobility/joint_states                             # the adapter's answer to the controls
ros2 topic echo mobility/joint_health --once --field status     # top row `joint_states`, then one row per joint
ros2 topic echo mobility/state --once                           # the drive state and its reason
```

### Troubleshooting

| Symptom | Cause | What to do |
|---|---|---|
| the launch stops with `<ip>:<port> is taken` | another endpoint holds the port | stop it, or give `port:=` |
| Unity cannot connect | the address differs from the ROS settings in Unity | `ros_ip:=` and the port of Unity's ROS settings must be the same |
| `unity/joint_states` is silent | Unity has not started (press Play), or it points at another address | check the endpoint log for a connection |
| `mobility/joint_states` stops when Unity pauses | a joint silent for `source_timeout` (0.15 s) is left out, and after `link_timeout` (0.15 s) Unity counts as not connected | `mobility/state` says `no_joint_states`; press Play again |
| the rover does not move, `effort` mode | efforts go to `unity/effort_cmd` only in `effort` mode | check `unity_control:=effort` and `ros2 topic hz unity/effort_cmd` |
| the steering oscillates in `effort` mode | the editor handles ROS messages once per frame, about 10 per second | use `setpoint` mode, or a headless run |
| `lockstep:=true` is refused | it is for `unity_control:=effort` only, and `link:=` needs it | `link:=` without `lockstep:=true` is refused as well |

## Modes

`unity_control:=` picks who closes the wheel loops.

| Mode | ROS runs | ROS sends | Wheel loops |
|---|---|---|---|
| `setpoint` (default) | teleop, kinematics, `wheel_controller` with `remote: true`, adapter | `mobility/wheel_setpoints`, `mobility/controller_config`, `mobility/controller_enable` | in Unity, every physics step (a C# copy of the PID, tested against the Python one) |
| `effort` | everything | `unity/effort_cmd` (the duties) | in ROS, over TCP |
| `twist` | teleop, adapter, `swerve_kinematics` (only for the steering modes) | `cmd_vel`, `mobility/steer_mode` | Unity's own servos |

Unity renders at about 10 frames per second in the editor and handles ROS messages once per frame, so in
`effort` mode the delay inside the loop makes the steering oscillate. `setpoint` mode is the one to use
there. `effort` is for high frame rates, such as a headless run.

## IMU and position estimate

`RoverImu.cs` attaches itself to the rover and sends `unity/imu` (Gazebo's IMU: mount, rate and noise,
checked against the model by a test) and the ground truth `unity/odom`. `unity_adapter` republishes them as
`imu/data` and `odom` with the ROS time, as it does for the joints, since Unity sends no clock.

```bash
ros2 launch rover_bringup mobility.launch.py parameters:=unity publish_tf:=false   # the filter publishes odom -> base_footprint
ros2 launch rover_ekf ekf.launch.py use_imu:=true
ros2 run rover_tests estimation_check.py 60     # while driving
```

ROS-TCP delivers Unity's messages once per rendered frame, so at editor frame rates the IMU stamps come in
bunches.

## Lockstep and the rover's link

`lockstep:=true link:=rover` with `unity_control:=effort` makes Unity step its physics only when `unity_adapter` answers,
with the rover's CAN link (rate, delay, jitter, losses) put back in between. Presets are `config/links/<name>.yaml`:
`rover`, `rover_fast`, `rover_today`. Commands, the table of presets and the reasons:
[docs/LOCKSTEP.md](docs/LOCKSTEP.md).

## Brake

`safety/brake` holds the wheels still on every target when it is engaged, and starts released: engage and release it as in
[rover_teleop](../../controls/teleop/rover_teleop/README.md#the-brake). In `setpoint` mode `wheel_controller` keeps its
safety states: while it brakes it keeps `controller_enable` true, and `swerve_kinematics` sends zero speed
and the steering where it is, so the loops in Unity hold the wheels. With feedback lost from any wheel the enable goes false and Unity
cuts the effort. In `twist` mode Unity listens to `safety/brake`
itself and stops following `cmd_vel`. The endpoint also hears `safety/brake` and `mobility/steer_mode` latched, so a Unity
that connects late gets the stop and the steering mode in use at once.

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), the adapter's parameters in `config/unity_drive.yaml`, the gains of the controls in `configs/mobility/parameters/unity.yaml`. Values are in the
convention of the drive stack: steering angle positive to the left, wheel speed positive forward, rad and
rad/s, effort -1 to 1. Unity sends its joints in that convention already, so no joint has a sign.

## Not here yet

Lidar and camera topics, and the auto tuner.

## Test

`rover test rover_unity`. Suites: `src/tests/unit/simulation/rover_unity` (adapter launch, drive parts, endpoint, link
emulator) and `src/tests/ros2/simulation/rover_unity` (adapter, lockstep, sensors, contract, launch, drive through a
fake Unity). The tests run against a fake Unity (`src/tests/support/fakes/fake_unity.py`), not the editor.
