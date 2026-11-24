# gz_ros2_control

A copy of the `gz_ros2_control` package (upstream tag `1.2.20`) with one change, so that it builds in this
workspace and takes the place of the `ros-jazzy-gz-ros2-control` package. The demos and tests are left out.

## The change

In `src/gz_system.cpp`, `GazeboSimSystem::write()` (marked `rover_gazebo patch`) removes the command component
left by the other control mode at the start of each joint update: `JointForceCmd` unless the joint is
effort-only, and `JointVelocityCmd` when it is.

## Why

The stock package creates a `JointForceCmd` the first time a joint runs in effort mode and never removes it.
gz-sim applies `JointForceCmd` in preference to `JointVelocityCmd` when both exist. So after `explicit_pid`
mode hands the steer and drive joints back to the position and velocity controllers, the switch reports
success but every later command is ignored until the simulator restarts. See
`../rover_gazebo/docs/VERIFICATION.md`.

Run from `install/setup.bash` so Gazebo loads this plugin and not the one in `/opt/ros/jazzy`. Remove this
package once the stock one clears stale command components on a mode switch.
