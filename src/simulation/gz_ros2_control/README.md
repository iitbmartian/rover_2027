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
