# gz_ros2_control

A copy of the `gz_ros2_control` package (upstream tag `1.2.20`) with one change. It takes the place of the
`ros-jazzy-gz-ros2-control` package. The demos and tests are left out.

## The change

In `src/gz_system.cpp`, `GazeboSimSystem::write()` (marked `rover_gazebo patch`) removes the command component
left by the other control mode at the start of each joint update: `JointForceCmd` unless the joint is effort
only, and `JointVelocityCmd` when it is.

## Why

The stock package creates a `JointForceCmd` the first time a joint runs in effort mode and never removes it.
gz-sim applies it in preference to `JointVelocityCmd`. So after a controller that used effort mode gives the joints back to a
position or velocity controller, the switch reports success but later commands are ignored until the simulator
restarts. Remove this package once the stock one clears stale commands on a mode switch.

## Run

The package has no launch file and no node of its own. The simulator loads its plugin through the `ros2_control`
block of the model (`rover_description/urdf/rover_ros2_control.xacro`), which `rover_bringup` `sim.launch.py` gives the controller settings
of `rover_gazebo` (`controllers_file`, through `joints.launch.py domain:=gazebo`, which publishes the model).

```bash
rover build gz_ros2_control
rover sim --headless              # loads the patched plugin
```

## Where it is

| Item | Place |
|---|---|
| the change | `gz_ros2_control/src/gz_system.cpp`, `GazeboSimSystem::write()`, marked `rover_gazebo patch` |
| upstream licence and changelog | `LICENSE`, `gz_ros2_control/CHANGELOG.rst` |
| owner | Ram Singhal, listed in the [root README](../../../README.md) with `rover_gazebo` |

## Test

The copy has no tests of its own, as `test_check_allow.yaml` records. The simulator drive tests in
`src/tests/sim/bringup/rover_bringup` and `src/tests/ros2/simulation/rover_gazebo` exercise it: `rover test sim`.
