# rover_2027

ROS 2 software for the IITB Mars Rover Team: autonomy, hardware drivers, controls, simulation and the
operator interfaces.

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Runs on the Jetson, the Intel NUC and development laptops.

## Packages

| Package | Group | Status |
|---|---|---|
| [`rover_msgs`](src/interfaces/rover_msgs) | interfaces | done |
| [`rover_description`](src/simulation/rover_description) | simulation | done |
| [`rover_gazebo`](src/simulation/rover_gazebo) | simulation | done |
| [`gz_ros2_control`](src/simulation/gz_ros2_control) | simulation | patched copy used by `rover_gazebo` |
| `rover_dashboard`, `rover_frames` | interfaces | planned |
| `rover_nav2`, `rover_ekf`, `rover_slam`, `rover_perception` | autonomy | planned |
| `cameras`, `sensors`, `rover_can`, `rover_joy`, `rover_comms`, `rover_actuation` | hardware | planned |
| `mobility`, `arm`, `bio` | controls | planned |
| `rover_unity` | simulation | planned |
| `rover_bringup` | bringup | planned |
| [`rover_tests`](src/tests/rover_tests), [`rover_test_utils`](src/tests/rover_test_utils) | tests | done |

Planned packages are folders with a short README and a `COLCON_IGNORE`. Remove the `COLCON_IGNORE` when the
package is added.

## Layout

```
src/
  interfaces/   rover_msgs, rover_frames, rover_dashboard
  autonomy/     navigation, SLAM, estimation, perception
  simulation/   robot description, Gazebo
  hardware/     cameras, sensors, CAN, joystick, radio link, actuator drivers
  controls/     mobility, arm, bio
  tests/        the tests, mirroring the groups above, plus rover_tests (runner, simulator checks)
                and rover_test_utils (helpers)
  bringup/      rover_bringup, the launch files per machine
deps/           third-party sources for vcstool
docker/         CI and development image
.claude/        repository tools and skills
```

Packages depend on the base packages in `src/interfaces` and on packages of their own group, not on other groups.
Only `src/bringup` and `src/tests` reach across groups.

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

See [CONTRIBUTING.md](CONTRIBUTING.md). To bring in existing code, see [docs/porting](docs/porting/README.md).
