# rover_gazebo

The rover in Gazebo: worlds, bridge and controller settings and
the drive adapter and the suspension controller. Driving itself is `rover_drive_control`.

| Node | Does |
|---|---|
| `gazebo_adapter.py` | the drive adapter: `mobility/effort_cmd` in, motor model torques out; the simulator's `gz/joint_states` in, `mobility/joint_states` and `mobility/joint_health` out |
| `gt_odom_tf.py` | ground truth odometry as the `odom` transform, for debugging SLAM |

The suspension is held by `RockerHoldController` (C++), which runs inside the simulator's control loop,
so its torques have no topic delay. Its law is in `include/rover_gazebo/rocker_coupler.hpp`, which does not import ROS.

The driven joints take torques through `TimedEffortController` (C++). A plain forward controller applies the last
command for ever, so this one commands zero torque once none has arrived for `command_timeout` seconds of simulated
time (`config/controllers.yaml`), as when the adapter or the clock bridge died.

## Where things are

| Task | File |
|---|---|
| the adapter node | `rover_gazebo/drive/gazebo_drive_node.py` |
| effort to joint torques, joint names and signs | `rover_gazebo/drive/joint_torques.py` |
| activating the effort controllers | `rover_gazebo/drive/controller_switch.py` |
| adapter settings | `config/gazebo_drive.yaml` |
| Gazebo wheel loop gains (`wheel_controller`) | `configs/mobility/parameters/gazebo.yaml` |
| the simulator launch: world, spawn, bridge, controllers | `launch/gazebo.launch.py` |
| the xacro arguments of the model in Gazebo | `rover_gazebo/launching/gazebo_model.py` |

## Run

```bash
rover build
# the brake starts released: the rover moves on the first command
rover sim                # the simulator on flat ground, or: rover sim ledge, bars, marsyard, empty_world
ros2 launch rover_bringup sim.launch.py world:=flat.sdf   # the same without the CLI
ros2 launch rover_teleop teleop.launch.py params:=configs/mobility/parameters/gazebo.yaml   # the brake, the keyboard window
ros2 launch rover_bringup mobility.launch.py parameters:=gazebo                            # the controls
```

`sim.launch.py` includes `gazebo.launch.py` (gz sim, the spawn, the bridge, the controllers) and then `joints.launch.py
domain:=gazebo`, which starts `robot_state_publisher` and `gazebo_adapter` (`adapter.launch.py`). It starts no brake, no
controls and no keyboard window, so the commands above are one terminal each. The launch files are listed in
[rover_bringup](../../bringup/rover_bringup/README.md#launch-files). `rover_gazebo` does not depend on `rover_bringup`.

### Arguments that matter

| Argument | Default | Meaning |
|---|---|---|
| `world` (`sim.launch.py`) | `flat.sdf` | a file of `worlds/`: `flat`, `ledge`, `bars`, `marsyard`, `empty_world` |
| `gui` | `true` | `false` runs the server alone (`rover sim --headless`) |
| `x`, `y`, `z`, `yaw` | `0`, `0`, `0.02`, `0` | spawn pose, m and rad |
| `mass_scale`, `physics_engine`, `gz_version`, `mesh_collision` | | model mass and the physics, as `sim.launch.py` lists them |

## Check that it works

```bash
ros2 node list | grep -E 'gazebo_adapter|robot_state_publisher'   # the adapter and the model run
ros2 topic hz gz/joint_states                                     # the simulator's joints, from joint_state_broadcaster
ros2 topic hz mobility/joint_states                               # the adapter's answer to the controls
ros2 topic echo mobility/joint_health --once --field status       # top row `joint_states`, then one row per joint
ros2 topic echo clock --once                                      # the bridge is up
```

With the controls and the teleop running, a command moves the rover: the keyboard window, or
`ros2 topic pub -r 10 cmd_vel_teleop geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.2}}}"`.

## Troubleshooting

| Symptom | Cause | What to do |
|---|---|---|
| `mobility/joint_states` is silent | no `gz/joint_states` (the simulator has not started its controllers), or a steering joint is stale | `mobility/joint_health`: the top row names the joint and its reason; wait for the spawn, or check `ros2 control list_controllers` |
| `mobility/state` says `no_joint_states` | the same | as above |
| the rover does not move | no controls, or the brake is engaged | start `mobility.launch.py parameters:=gazebo` and `teleop.launch.py`; `ros2 topic echo safety/brake --once` |
| the wheels go slack after a moment | no effort for `effort_timeout` (0.25 s), then zero duty; the controllers command zero after `command_timeout` | keep `mobility/effort_cmd` flowing; the controls do it while a command arrives |

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). The suspension and
controller settings are in `config/controllers.yaml`, the adapter's
settings in `config/gazebo_drive.yaml`, the bridged sensors in `config/bridge.yaml`.

`docs/DESIGN.md` explains the suspension and the fixes to the CAD export, `docs/INTEGRATION.md` the topics,
frames and driving modes.

## Test

```bash
rover test rover_gazebo        # unit and ros2 suites
rover test sim rover_gazebo    # needs the simulator
```

Suites: `src/tests/unit/simulation/rover_gazebo` (adapter launch, joint order and torques, C++ rocker
coupler and command watchdog) and `src/tests/ros2/simulation/rover_gazebo` (adapter node, contract, ground truth
transform, settings). Simulator checks and measurements: `src/tests/sim/checks`.
