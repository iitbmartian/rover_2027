# rover_unity

The rover in Unity. This package holds the ROS side: the endpoint Unity
connects to, the drive adapter `unity_adapter` and its settings. Driving itself is `rover_drive_control`, the same stack as on every
other target (see `docs/structure/targets.md`).

| Part | Does |
|---|---|
| `unity_adapter.py` | the drive adapter: Unity's joints to `mobility/wheel_feedback`, efforts to Unity, IMU and ground truth relayed |
| `unity_endpoint.py` | the ROS-TCP server Unity connects to, with Nagle's algorithm off |
| `launch/endpoint.launch.py` | starts the endpoint alone |

The endpoint needs ROS-TCP-Endpoint, pinned in `deps/third_party.repos` and imported by `tools/rover setup`.

## Where things are

| Task | File |
|---|---|
| the adapter node | `rover_unity/drive/unity_drive_node.py` |
| the effort array, the sensor relay, the link log | `rover_unity/drive/` |
| lockstep rules, and their ROS side | `rover_unity/lockstep/` |
| the emulated link and its sensors | `rover_unity/link/` |
| adapter and Unity wheel loop settings | `config/drive/adapter.yaml` |
| link presets for `link:=<name>` | `config/links/<name>.yaml` |

## Run

```bash
rover build
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard
# then press Play in Unity
ros2 launch rover_unity endpoint.launch.py      # the ROS-TCP endpoint alone
ros2 launch rover_unity adapter.launch.py       # the drive adapter alone, files given by rover_bringup
```

The launch starts the endpoint on `127.0.0.1:10000`. Use `ros_ip:=` to bind another address, or
`start_endpoint:=false` when it runs elsewhere. Unity's ROS settings must point at the same address.

## Modes

`unity_control:=` picks who closes the wheel loops.

| Mode | ROS runs | ROS sends | Wheel loops |
|---|---|---|---|
| `setpoint` (default) | teleop, kinematics, `wheel_controller` with `remote: true`, adapter | `mobility/wheel_setpoints`, `mobility/controller_config`, `mobility/controller_enable` | in Unity, every physics step (a C# copy of the PID, tested against the Python one) |
| `effort` | everything | `unity/effort_cmd` | in ROS, over TCP |
| `twist` | teleop, adapter, `swerve_kinematics` (only for the steering modes) | `cmd_vel`, `mobility/steer_mode` | Unity's own servos |

Unity renders at about 10 frames per second in the editor and handles ROS messages once per frame, so in
`effort` mode the delay inside the loop makes the steering oscillate. `setpoint` mode is the one to use
there. `effort` is for high frame rates, such as a headless run.

## IMU and position estimate

`RoverImu.cs` attaches itself to the rover and sends `unity/imu` (Gazebo's IMU: mount, rate and noise,
checked against the model by a test) and the ground truth `unity/odom`. `unity_adapter` republishes them as
`imu/data` and `odom` with the ROS time, as it does for the joints, since Unity sends no clock.

```bash
ros2 launch rover_bringup mobility.launch.py domain:=unity estimation:=true input:=keyboard
ros2 run rover_tests estimation_check.py 60     # while driving
```

ROS-TCP delivers Unity's messages once per rendered frame, so at editor frame rates the IMU stamps come in
bunches. Not tried in the Unity editor here; roll and pitch signs on a slope are not tested.

## Lockstep and the rover's link

```bash
ros2 launch rover_bringup mobility.launch.py domain:=unity unity_control:=effort lockstep:=true link:=rover
```

Unity steps its physics only when `unity_adapter` answers, so frame rate and ROS-TCP timing leave the loop,
and ROS runs on Unity's physics time (`/clock`). The adapter puts the rover's CAN link back in between:
reading rate, delay, jitter, losses, the steering sensor's step. Without `link:=` there is no delay.

| `link:=` | Readings | Use |
|---|---|---|
| `rover` | 55 Hz | boards as the electronics team described them, not yet confirmed |
| `rover_fast` | 180 Hz | the most the C++ CAN chain was seen to carry on the Pi |
| `rover_today` | 5 Hz | the one real board today, driving breaks up |

The delays in the three files are measured on the Pi 5 with the C++ driver. Not tried in the Unity editor.

## E-stop

`safety/estop` holds the wheels still on every target when it is engaged, and starts released: engage and release it as in
[rover_drive_control](../../controls/mobility/rover_drive_control/README.md#e-stop). In `setpoint` mode `wheel_controller` keeps its
safety states: while it brakes it keeps `controller_enable` true, and `swerve_kinematics` sends zero speed
and the steering where it is, so the loops in Unity hold the wheels. With feedback lost from any wheel the enable goes false and Unity
cuts the effort. In `twist` mode Unity listens to `safety/estop`
itself and stops following `cmd_vel`.

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/drive/adapter.yaml`. Values are in the
convention of the drive stack: steering angle positive to the left, wheel speed positive forward, rad and
rad/s, effort -1 to 1. Unity sends its joints in that convention already, so no joint has a sign.

## Not here yet

Lidar and camera topics, and the auto tuner.
Nothing in this package has run against Unity itself, only against a fake one.
