# rover_gazebo

The rover in Gazebo: worlds, bridge and controller settings and
the drive adapter and the suspension controller. Driving itself is `rover_drive_control`.

| Node | Does |
|---|---|
| `gazebo_adapter.py` | the drive adapter: `mobility/effort_cmd` in, motor model torques out; the simulator's joint states in, `mobility/joint_states` and `mobility/joint_health` out, and `mobility/suspension_states` for the model joints |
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
| adapter and Gazebo wheel loop settings | `config/gazebo_drive.yaml` |

## Run

```bash
rover build
# the brake starts released: the rover moves on the first command
rover sim                # flat ground, or: rover sim ledge, bars, marsyard, empty_world
ros2 launch rover_gazebo adapter.launch.py use_sim_time:=true   # the drive adapter alone, files given by rover_bringup (arguments of NodeSettings)
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard   # simulator and drive stack
```

## Interfaces

Topics are listed in [`contract.yaml`](contract.yaml). The suspension and
controller settings are in `config/controllers.yaml`, the drive
stack's settings in `config/gazebo_drive.yaml`, the bridged sensors in `config/bridge.yaml`.

`docs/DESIGN.md` explains the suspension and the fixes to the CAD export, `docs/INTEGRATION.md` the topics,
frames and driving modes.

## Test

```bash
rover test rover_gazebo        # unit and ros2 suites
rover test sim rover_gazebo    # needs the simulator
```

Suites: `src/tests/unit/simulation/rover_gazebo` (adapter launch, joint order and torques, suspension relay, C++ rocker
coupler and command watchdog) and `src/tests/ros2/simulation/rover_gazebo` (adapter node, contract, ground truth
transform, settings). Simulator checks and measurements: `src/tests/sim/checks`.
