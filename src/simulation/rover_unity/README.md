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
| adapter and Unity wheel loop settings | `config/unity_drive.yaml` |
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

## Two rovers

`rover_model:=old|v82` on `mobility.launch.py` (Unity target only) picks the rover. It sets the ROS side (geometry,
robot model, `config/unity_drive_v82.yaml` gains) and tells Unity through `unity/rover_model`, where `RoverSelector`
shows the matching rover. `-rover old|v82` on Unity's command line does the same without ROS. `v82` is the new rover
with its arm held in place and the motor values of `rover_motors.yaml`. `estimation:=true` is refused with `v82`: the
EKF launch has no geometry argument yet. The choice holds for one Play; press Play again to change it.

For drive measurements add `-flatGround` to Unity's command line: the rover stands on a flat deck above the
terrain, so rocks and props do not disturb the run. `DriveCheck` (`project/Tools/DriveCheck/drive_check.py`) drives
forward, arc, reverse, crab, spot, explicit and brake, and reports the steering and drive error of each.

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
bunches.

## Lockstep and the rover's link`lockstep:=true link:=rover` with `unity_control:=effort` makes Unity step its physics only when `unity_adapter` answers, with therover's CAN link (rate, delay, jitter, losses) put back in between. Presets are `config/links/<name>.yaml`: `rover`, `rover_fast`,`rover_today`. Commands, the table of presets and the reasons: [docs/LOCKSTEP.md](docs/LOCKSTEP.md).
## Brake

`safety/brake` holds the wheels still on every target when it is engaged, and starts released: engage and release it as in
[rover_drive_control](../../controls/mobility/rover_drive_control/README.md#brake). In `setpoint` mode `wheel_controller` keeps its
safety states: while it brakes it keeps `controller_enable` true, and `swerve_kinematics` sends zero speed
and the steering where it is, so the loops in Unity hold the wheels. With feedback lost from any wheel the enable goes false and Unity
cuts the effort. In `twist` mode Unity listens to `safety/brake`
itself and stops following `cmd_vel`. The endpoint also hears `safety/brake` and `mobility/steer_mode` latched, so a Unity
that connects late gets the stop and the steering mode in use at once.

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/unity_drive.yaml`. Values are in the
convention of the drive stack: steering angle positive to the left, wheel speed positive forward, rad and
rad/s, effort -1 to 1. Unity sends its joints in that convention already, so no joint has a sign.

## Not here yet

Lidar and camera topics, and the auto tuner.

## Test

`rover test rover_unity`. Suites: `src/tests/unit/simulation/rover_unity` (adapter launch, drive parts, endpoint, link
emulator) and `src/tests/ros2/simulation/rover_unity` (adapter, lockstep, sensors, contract, launch, drive through a
fake Unity). The tests run against a fake Unity (`src/tests/support/fakes/fake_unity.py`), not the editor.
