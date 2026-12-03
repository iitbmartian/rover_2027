# rover_unity

The rover in Unity. This package holds the ROS side: the endpoint Unity
connects to. The adapter and the target's settings (`unity_adapter`, `config/unity.yaml`) are in
`rover_actuation`. Driving itself is `rover_mobility`, the same stack as on every
other target (see `docs/structure/targets.md`).

| Part | Does |
|---|---|
| `unity_endpoint.py` | the ROS-TCP server Unity connects to, with Nagle's algorithm off |
| `launch/endpoint.launch.py` | starts the endpoint alone |

The endpoint needs ROS-TCP-Endpoint, pinned in `deps/third_party.repos` and imported by `./rover setup`.

## Run

```bash
./rover build
ros2 launch rover_bringup mobility.launch.py domain:=unity input:=keyboard
# then press Play in Unity
```

The launch starts the endpoint on `127.0.0.1:10000`. Use `ros_ip:=` to bind another address, or
`start_endpoint:=false` when it runs elsewhere. Unity's ROS settings must point at the same address.

## Modes

`unity_control:=` picks who closes the wheel loops.

| Mode | ROS runs | ROS sends | Wheel loops |
|---|---|---|---|
| `setpoint` (default) | teleop, kinematics, `wheel_controller` with `remote: true`, adapter | `mobility/wheel_setpoints`, `mobility/controller_config`, `mobility/controller_enable` | in Unity, every physics step (a C# copy of the PID, tested against the Python one) |
| `effort` | everything | `unity/effort_cmd` | in ROS, over TCP |
| `twist` | teleop, adapter | `cmd_vel`, `mobility/steer_mode` | Unity's own servos |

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

## E-stop

`mobility/estop` holds the wheels still on every target. In `setpoint` mode `wheel_controller` keeps its
safety states: while it brakes it keeps `controller_enable` true, and `swerve_kinematics` sends zero speed
and the steering where it is, so the loops in Unity hold the wheels. With feedback lost or the controller
disarmed the enable goes false and Unity cuts the effort. In `twist` mode Unity listens to `mobility/estop`
itself and stops following `cmd_vel`.

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `rover_actuation/config/unity.yaml`. Values are in the
convention of the drive stack: steering angle positive to the left, wheel speed positive forward, rad and
rad/s, effort -1 to 1. Unity sends its joints in that convention already, so no joint has a sign.

## Not here yet

Lockstep (Unity steps physics only when ROS answers) with a link emulator, lidar, clock and camera
topics, and the auto tuner.
Nothing in this package has run against Unity itself, only against a fake one.
