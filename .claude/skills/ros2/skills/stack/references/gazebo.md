# Gazebo Harmonic and ros_gz

Jazzy pairs with Gazebo Harmonic (`gz sim`). Names starting `ign` or `gazebo_ros` belong to other versions.

| Package | Does |
|---|---|
| `ros_gz_sim` | launch files and the `create` spawner |
| `ros_gz_bridge` | topics and a few services between ROS and Gazebo Transport |
| `gz_ros2_control` | controller manager inside the simulator |

## Launch and spawn

```bash
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"       # server and window
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r -s empty.sdf"    # headless: server only
ros2 run ros_gz_sim create -topic robot_description -name demo_bot -z 0.3
ros2 run ros_gz_sim create --helpshort
```

`-r` starts unpaused. A paused simulation holds `/clock` still. Sensors that render (camera, depth,
GPU lidar) also need a rendering back end when headless (`--headless-rendering`).

A world needs a system plugin per feature, such as physics, scene broadcaster, sensors and IMU. A world that lists
any plugin gets only the listed ones, so a silent sensor often means a missing system.

Resources: set `GZ_SIM_RESOURCE_PATH` in launch, or export from `package.xml`:

```xml
<export>
  <gazebo_ros gazebo_model_path="${prefix}/../"/>
</export>
```

## Bridge

Config file, a YAML list:

```yaml
- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS
- ros_topic_name: "scan"
  gz_topic_name: "scan"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS
```

`direction` is `GZ_TO_ROS`, `ROS_TO_GZ` or `BIDIRECTIONAL` (default). Other keys: `lazy`, `subscriber_queue`,
`publisher_queue`, `qos_profile`, `frame_id`. YAML takes no launch substitutions.

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/path/bridge.yaml
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

On the command line the second separator gives the direction: `@` both ways, `[` Gazebo to ROS, `]` ROS to Gazebo.

Give each topic one direction. Bridge `/clock` one way only, so that Gazebo is its sole source.

Gazebo sensor messages carry scoped frame names. Set the sensor's frame in the model (`<gz_frame_id>`,
unverified) or the bridge `frame_id`, so it matches a TF frame. Camera data needs an `_optical` frame.

## Simulation time

Set `use_sim_time: true` on every node, including RViz, `robot_state_publisher` and tools. The controller manager
that `gz_ros2_control` starts already has it.

## ros2_control in the simulator

```xml
<ros2_control name="DemoSystem" type="system">
  <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  <!-- joints and interfaces -->
</ros2_control>
<gazebo>
  <plugin filename="libgz_ros2_control-system.so" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
    <parameters>$(find demo_sim)/config/controllers.yaml</parameters>
  </plugin>
</gazebo>
```

Start the controller spawners after the model is spawned. Effort and velocity commands apply directly. A velocity
command accelerates a wheel instantly, which can cause slip and odometry error. A position command becomes a
velocity set by `position_proportional_gain`.

## Gazebo side tools

```bash
gz topic -l
gz topic -e -t /scan
gz topic -i -t /scan        # type and publishers
```

## Faults

| Symptom | Check | Fix |
|---|---|---|
| ROS topic exists, silent | `gz topic -l` for the exact Gazebo name | correct `gz_topic_name`, type or direction |
| Gazebo topic absent | world system plugins, sensor `always_on`, update rate | add the system or fix the sensor |
| `No clock received` | `/clock` bridge, simulation paused | bridge the clock, start with `-r` |
| `can't compare times with different time sources` | `use_sim_time` on the controller manager | set it true |
| model missing | `create` log, world name, resource path | fix the path; spawn after the server is up |
| robot slides or drifts at rest | friction, inertia, joint damping | tune the model ([urdf-xacro.md](urdf-xacro.md)) |
| simulation far slower than real time | rendering sensors, mesh collisions | lower rates and resolution, simplify collisions |

## Sources

- [ROS 2 integration](https://gazebosim.org/docs/harmonic/ros2_integration/),
  [launching from ROS 2](https://gazebosim.org/docs/harmonic/ros2_launch_gazebo/),
  [sensors](https://gazebosim.org/docs/harmonic/sensors/)
- [ros_gz_bridge](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md),
  [ros_gz_sim](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_sim/README.md)
- [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)

Distilled and rewritten for rover_2027 from the Gazebo documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors, and from ros_gz and
gz_ros2_control ([Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)). Changed from the original. Checked
2026-12-07 for Jazzy.
