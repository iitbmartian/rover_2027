# rover_unity

The rover in Unity. This package holds the ROS side: the drive stack's adapter, the endpoint Unity
connects to and the target's settings. Driving itself is `rover_mobility`, the same stack as on every
other target (see `docs/structure/targets.md`).

| Part | Does |
|---|---|
| `unity_adapter.py` | Unity's joint states in, feedback out; in effort mode the efforts go to Unity |
| `unity_endpoint.py` | the ROS-TCP server Unity connects to, with Nagle's algorithm off |
| `config/unity.yaml` | the adapter's and the wheel controller's settings for Unity |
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

## E-stop

`mobility/estop` holds the wheels still on every target. In `setpoint` mode `wheel_controller` keeps its
safety states: while it brakes it keeps `controller_enable` true, and `swerve_kinematics` sends zero speed
and the steering where it is, so the loops in Unity hold the wheels. With feedback lost or the controller
disarmed the enable goes false and Unity cuts the effort. In `twist` mode Unity listens to `mobility/estop`
itself and stops following `cmd_vel`.

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/unity.yaml`. Values are in the
convention of the drive stack: steering angle positive to the left, wheel speed positive forward, rad and
rad/s, effort -1 to 1. Unity sends its joints in that convention already, so no joint has a sign.

## Not here yet

Lockstep (Unity steps physics only when ROS answers) with a link emulator, lidar, the sensor topics of
the Gazebo target (odometry, IMU, clock, camera names) and the auto tuner.
Nothing in this package has run against Unity itself, only against a fake one.
