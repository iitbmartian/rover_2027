# rover_2027

ROS 2 software for the IITB Mars Rover Team: autonomy, electronics and controls, communications, sensors,
simulation and user interfaces.

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Runs on the Jetson, the Intel NUC and development laptops.

## Packages

| Package | Group | Status |
|---|---|---|
| [`rover_msgs`](src/interfaces/rover_msgs) | interfaces | done |
| [`rover_description`](src/simulation/rover_description) | simulation | done |
| [`rover_gazebo`](src/simulation/rover_gazebo) | simulation | done |
| [`gz_ros2_control`](src/simulation/gz_ros2_control) | simulation | patched copy used by `rover_gazebo` |
| `rover_nav2`, `rover_ekf`, `rover_slam`, `rover_strategy`, `rover_perception` | autonomy | planned |
| `bringup` | bringup | planned |
| `can_controller`, `joy_teleop`, `arm_control`, `gripper`, `mobility` | electronics | planned |
| `luckfox_multicam`, `base_station` | comms | planned |
| `cmd_vel_to_drive` | bridges | planned |
| `rover_can_ids`, `rover_frames` | common | planned |
| `cameras`, `rover_unity` | sensors, simulation | planned |

Planned packages are folders with a short README and a `COLCON_IGNORE`. Remove the `COLCON_IGNORE` when the
package is added.

## Layout

```
src/
  interfaces/   messages, services, actions (rover_msgs)
  common/       small shared libraries
  electronics/  CAN, mobility, arm, gripper, joystick
  autonomy/     navigation, SLAM, estimation, strategy, perception
  comms/        camera streaming, base station link
  sensors/      camera and sensor packages
  simulation/   robot description, Gazebo
  bridges/      glue between subsystems
  bringup/      launch files per machine (a single package)
  biobox/       biobox (a single package)
  ui/           user interfaces
deps/           third-party sources for vcstool
docker/         CI and development image
.claude/        repository tools and skills
```

Packages depend on `rover_msgs` and `src/common`, not on each other. Only `src/bringup` ties packages together.

## Build and test

```bash
sudo apt install git-lfs python3-vcstool python3-colcon-common-extensions python3-rosdep
git lfs install
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
vcs import src/third_party < deps/third_party.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose
```

Install `pre-commit` and run `pre-commit install` once. CI runs the same checks on every pull request.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).
