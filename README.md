# rover_2027

ROS 2 software for the IITB Mars Rover Team: autonomy, hardware drivers, controls, simulation and the
operator interfaces. It runs on the Jetson, the Intel NUC and development laptops.

## Start here

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `git`.

```bash
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
./rover setup      # installs what the repo needs, asks for sudo
./rover build
```

## Every day

| Command | Does |
|---|---|
| `./rover build [package]` | build all, or one package and what it needs |
| `./rover test [package]` | run all tests, or one package's |
| `./rover check` | the style and repository checks CI runs |
| `./rover new <group> <name>` | create a package with its tests |
| `./rover sim [world]` | start the Gazebo simulator, `--headless` for no window, `--autonomy` adds the autonomy stack |

`./rover` sources ROS itself. Add `--dry-run` to see the commands it runs.

## Where things are

```
src/
  interfaces/   messages, robot description, the shared drive code and helpers (rover_msgs, rover_description,
                rover_drive_io, rover_kinematics, rover_ros_utils); planned: rover_frames, rover_dashboard
  autonomy/     navigation, SLAM, estimation, perception
  simulation/   Gazebo, gz_ros2_control, Unity
  hardware/     cameras, sensors, CAN, joystick, radio link, actuator drivers
  controls/     mobility, arm, bio
  bringup/      rover_bringup, the launch files per machine
  tests/        the tests, mirroring the groups above, plus rover_tests and rover_test_utils
docs/           how the code is organised, how to port, port plans
deps/           third-party sources for vcstool
```

Packages depend on the base packages in `src/interfaces` and on packages of their own group, not on other
groups. Only `src/bringup` and `src/tests` reach across groups.

## Packages

| Package | Group | Status |
|---|---|---|
| [`rover_msgs`](src/interfaces/rover_msgs) | interfaces | done |
| [`rover_drive_io`](src/interfaces/rover_drive_io) | interfaces | done: base of every adapter, topic names and helpers shared by the drive stack |
| [`rover_description`](src/interfaces/rover_description) | interfaces | done |
| [`rover_kinematics`](src/interfaces/rover_kinematics), [`rover_ros_utils`](src/interfaces/rover_ros_utils) | interfaces | done |
| [`rover_gazebo`](src/simulation/rover_gazebo) | simulation | done |
| [`gz_ros2_control`](src/simulation/gz_ros2_control) | simulation | patched copy used by `rover_gazebo` |
| [`rover_ekf`](src/autonomy/rover_ekf), [`rover_slam`](src/autonomy/rover_slam), [`rover_nav2`](src/autonomy/rover_nav2) | autonomy | done in simulation |
| [`rover_teleop`](src/controls/rover_teleop) | controls | done |
| [`rover_mobility`](src/controls/rover_mobility) | controls | drive stack, tested in mock and Gazebo |
| [`rover_mobility_can`](src/hardware/rover_mobility_can) | hardware | real rover adapter, not tried on the rover |
| [`rover_can`](src/hardware/rover_can) | hardware | CAN bus driver, not tried on hardware |
| [`rover_actuation`](src/hardware/rover_actuation) | hardware | wheel, wrist, base and ODrive boards over CAN, not tried on hardware |
| [`rover_bringup`](src/bringup/rover_bringup) | bringup | simulator and autonomy launch |
| `rover_perception` | autonomy | planned |
| `rover_dashboard`, `rover_frames` | interfaces | planned |
| [`rover_unity`](src/simulation/rover_unity) | simulation | Unity project, drive adapter and endpoint. No lidar or IMU yet |
| `cameras`, `sensors`, `rover_joy`, `rover_comms` | hardware | planned |
| `arm`, `bio` | controls | planned |
| [`rover_tests`](src/tests/rover_tests), [`rover_test_utils`](src/tests/rover_test_utils) | tests | done |

Planned packages are folders with a short README and a `COLCON_IGNORE`.

## More

- [CONTRIBUTING.md](CONTRIBUTING.md): how to make a change
- [docs/structure](docs/structure/README.md): where code goes
- [docs/porting](docs/porting/README.md): bringing in existing code
- [docs/can](docs/can/README.md): the CAN architecture
