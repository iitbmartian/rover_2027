# Using the simulation from your own code

## What the package puts on the graph

| Topic | Type | Direction | Where it comes from |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | in | you, teleop, or a nav stack |
| `/mobility/steer_mode` | `std_msgs/String` | in | `ackermann`, `crab`, `spot` or `explicit` |
| `/joint_states` | `sensor_msgs/JointState` | out | `joint_state_broadcaster` |
| `/odom` | `nav_msgs/Odometry` | out | Gazebo, bridged. Ground truth |
| `/tf`, `/tf_static` | | out | `robot_state_publisher` |
| `/steer_pid_controller/commands` | `std_msgs/Float64MultiArray` | in | four steering torques, N m |
| `/wheel_pid_controller/commands` | `std_msgs/Float64MultiArray` | in | four wheel torques, N m |
| `/mobility/steer_aim` | `std_msgs/Float64` | out | explicit mode's shared wheel angle, radians |
| `/mobility/effort_cmd` | `sensor_msgs/JointState` | in | the drive stack's efforts, -1 to 1 per joint, read by `gazebo_adapter` |
| `/mobility/joint_states` | `sensor_msgs/JointState` | out | the wheel angles and speeds, published by `gazebo_adapter` |
| `/gz/joint_states` | `sensor_msgs/JointState` | out | every joint of the model, the suspension too, from `joint_state_broadcaster`; read by `gazebo_adapter` and `robot_state_publisher` |

The drive stack (`rover_drive_control`, see its README) turns `cmd_vel` into efforts. The `gazebo_adapter` node turns
the efforts into the joint torques on the two `*_pid_controller/commands` topics.

Onboard sensors, all bridged from Gazebo:

| Topic | Type | Sensor | Rate |
|---|---|---|---|
| `/imu/data` | `sensor_msgs/Imu` | IMU, centre of the chassis | 100 Hz |
| `/lidar/points` | `sensor_msgs/PointCloud2` | 3D GPU lidar, roof mount, 360 deg | 5 Hz |
| `/lidar/scan` | `sensor_msgs/LaserScan` | same lidar, re-bridged as a 2D scan | 5 Hz |
| `/camera/image_raw` | `sensor_msgs/Image` | RGBD camera, front mount, colour | 15 Hz |
| `/camera/depth_image` | `sensor_msgs/Image` | same camera, depth | 15 Hz |
| `/camera/points` | `sensor_msgs/PointCloud2` | same camera, coloured point cloud | 15 Hz |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | same camera, intrinsics | 15 Hz |

`/odom` is ground truth taken from the simulator, not wheel odometry. Treat it as the
thing you check your estimator against, not as an input to it. Real wheel odometry can
be integrated from `/joint_states`, which carries all eight driven joints plus the four
rocker joints.

## Driving it from your own code

Publish a `TwistStamped` on `/cmd_vel`, not a plain `Twist`. It is stamped to match
Nav2, whose velocity chain runs with `enable_stamped_cmd_vel: true`. A plain `Twist`
publisher on the same topic never connects, because ROS 2 does not match a publisher and
subscriber of different types, and it logs nothing to say so. The body-motion fields are
those of a plain `Twist`, moved under `.twist`. `command_timeout` runs from when a
message arrives, not from `header.stamp`: Nav2 stamps in sim time and the teleops in
wall time, so the stamp cannot be compared against one clock. Stamp it anyway, with
`frame_id` `base_footprint`. What the `.twist` fields mean depends on the mode:

| Mode | `twist.linear.x` | `twist.linear.y` | `twist.angular.z` |
|---|---|---|---|
| `ackermann` | forward speed | ignored | yaw rate, capped by the tightest turn radius |
| `crab` | forward speed | sideways speed | ignored |
| `spot` | ignored | ignored | spin rate |
| `explicit` | wheel speed, all four | ignored | steering sweep rate |

Ackermann is the mode a nav stack wants: it is ordinary differential-drive
`TwistStamped`/`.twist` semantics, with the yaw rate limited so the turn stays inside
what the steering can reach. Crab and spot are there because the rover can do them and
a planner might want them, not because anything needs them by default.

Explicit is not a body-velocity mode at all, so read its row carefully. `twist.angular.z`
is still rad/s, but it is the rate the steering sweeps at rather than the rate the body
yaws at, and `swerve_kinematics` integrates it into one angle shared by all four
wheels. `twist.linear.x` is then handed to every wheel as its own speed, scaled only by
the adapter's duty and motor model. Nothing solves for where the rover will go.

Two things follow from that. The aim persists: stop publishing and the 0.5 s `command_timeout` zeroes the rate, so
the drive coasts down while the wheels stay pointed where you left them. And because the node owns the angle
rather than the publisher, it echoes it on `/mobility/steer_aim`, which is how you close the loop if you want to
command an absolute angle rather than a rate. Switching into explicit mode sweeps the wheels back to straight
ahead first, so you always start from a known pose.

One consequence follows you wherever the aim comes from, hand-driven or published by your own code: hold a large aim while driving and the chassis creeps and yaws on its own, worse the closer the aim sits to 90 degrees. This is not the steering joint running out of travel; at 90 degrees it still has ten degrees of margin before its hard stop. It is the suspension coupling's own residual, which exists at every aim and every mode, finding nothing to resist it once the wheels stop pointing along the chassis rather than across it. `src/tests/sim/checks/docs/rover_gazebo_verification.md` has the numbers, measured under crab mode, which reaches the same wheel geometry. Nothing here saturates, so a tighter aim clamp trades away range for less exposure to this, it does not remove a limit fight that was never happening.

To bypass the drive stack, start `gazebo.launch.py` of this package alone (`sim.launch.py` also starts
`gazebo_adapter`, which publishes the same topics) and publish the two torque topics yourself, without pause: a torque lasts `command_timeout` (0.5 s of simulated time).
Joint order is front-left, front-right, back-left, back-right in both (`steer_pid_controller` and
`wheel_pid_controller` in `controllers.yaml`).
Signs are in `rover_description/config/rover_kinematics.yaml`; one of the four wheel joints turns the
opposite way to the others because its drive axis is inverted in the CAD, so do not assume they are
uniform.

## Swapping the controllers

`config/controllers.yaml` is an ordinary ros2_control configuration. The steering and wheel
controllers are effort group controllers (`rover_gazebo/TimedEffortController`), forward controllers with a
command timeout and no feedback of their own: the loops are closed by the drive stack.

If you would rather drive the joints another way, replace the entries in that file and spawn yours
instead. The hardware interface exports `position`, `velocity` and `effort` state on all eight driven
joints, `position` and `effort` command on the four steering joints and `velocity` and `effort`
command on the four wheels.

## Frames

```
odom
  base_footprint          on the ground, under the rover centre
    base_link             ROS convention: x forward, y left, z up
      chassis_link        the CAD frame: x back, y up, z left
        FLS ... FRD       everything else, in CAD frames
```

`base_footprint` to `base_link` is a fixed 0.7225 m lift, which is where the ground sits
relative to the chassis origin. `base_link` to `chassis_link` is the rotation that
undoes the export's Y-up convention. Point your nav stack at `base_link` or
`base_footprint` and ignore the rest.

Nothing publishes `odom` to `base_footprint` by default. That transform is your estimator's job. For debugging,
`gt_odom_tf` republishes the simulator's ground truth pose as that transform (SLAM starts it with
`odom_source:=ground_truth`).

## Adding sensors

Sensors go in `rover_description/urdf/rover_sensors.xacro` next to the IMU, as a `<gazebo reference=...>`
block with a `<sensor>` inside, and then a line in `config/bridge.yaml` to carry the
topic across. The worlds deliberately declare no plugins, so Gazebo loads its default
system set, which already includes the sensor systems. If you write your own world,
either leave its plugin list empty or copy the default set in, or sensors will go quiet
with no error.

## Things that will bite

**Joint names carry a `_joint` suffix, except the wheel joints.** `FLS_joint`, not `FLS`: SDF will not load a
model whose joint shares a name with a link, and the CAD export named them identically. The eight wheel joints are
`fl_steer` to `br_drive`, the names of the drive stack, with their axes turned so that every sign is +1. Link and
frame names are unchanged.

**The rocker joints already have an owner.** All four carry effort command interfaces,
claimed by `rocker_coupling_controller` (C++, `RockerHoldController`). Do not
spawn a second controller against them.

**The suspension has one degree of freedom, not four.** If you are reading
`/joint_states` to work out ride height, the four rocker angles are not independent;
three of them are fixed multiples of `FLS_joint`.

**Mass is as exported.** 63.9 kg of chassis and 9.87 kg per wheel, about 107 kg all in.
That is almost certainly SolidWorks default density on solid bodies rather than the real
rover. It matches the Unity simulation, so results carry across, but if you want the
real thing pass `mass_scale:=` to bring everything down together.
