# rover_2027

ROS 2 software for the IITB Mars Rover Team: autonomy, hardware drivers, controls, simulation and the
operator interfaces. It runs on the Jetson, the Intel NUC and development laptops.

## Setup

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and `git`.

```bash
git clone git@github.com:iitbmartian/rover_2027.git && cd rover_2027
./rover setup      # installs what the repo needs, asks for sudo
./rover build
```

## Commands

| Command | Does |
|---|---|
| `./rover build [package]` | build all, or one package and what it needs |
| `./rover test [package]` | run all tests, or one package's |
| `./rover check` | the style and repository checks CI runs |
| `./rover new <group> <name>` | create a package with its tests |
| `./rover can <action> [board ...]` | `start`, `stop`, `restart` or `status` of the CAN bus or of single boards |
| `./rover sim [world]` | start the Gazebo simulator, `--headless` for no window, `--autonomy` adds the autonomy stack |

`./rover` sources ROS itself. Add `--dry-run` to see the commands it runs.

## Structure

```
src/
  interfaces/   messages, robot description, kinematics and the shared helpers (rover_msgs, rover_description,
                rover_kinematics, rover_ros_utils); planned: rover_dashboard
  autonomy/     navigation, SLAM, estimation, perception
  simulation/   Gazebo, gz_ros2_control, Unity
  hardware/     cameras, sensors, CAN, joystick, radio link, actuator drivers
  controls/     mobility, arm, bio
  bringup/      rover_bringup, the launch files per machine
  tests/        the tests, mirroring the groups above, plus rover_tests and rover_test_utils
docs/           how the code is organised, how to port, port plans
deps/           third-party sources for vcstool
firmware/       microcontroller code (STM32, ESP32) and its skills, not built by colcon
```

Packages depend on the base packages in `src/interfaces` and on packages of their own group, not on other
groups. Only `src/bringup`, `src/tests` and `localisation_testing` reach across groups.

## Maintainers

As in [`.github/CODEOWNERS`](.github/CODEOWNERS):

```
# everything else: repo files, tools, docker, etc.
*                           @ramsinghal08

# autonomy
/src/**/rover_ekf/           @NishantM747
/src/**/rover_nav2/          @ramsinghal08
/src/**/rover_slam/          @sohanchelekar276

# hardware
/src/**/rover_can/           @ramsinghal08 @RitvikNainawatee1
/src/**/rover_actuators/     @ramsinghal08
/src/**/rover_sensors/       @ramsinghal08

# controls
/src/**/rover_mobility/      @ApratimAnand336 @emphiasarmlorn

# simulation
/src/**/rover_gazebo/        @Pradyun-307
/src/**/rover_unity/         @ApratimAnand336

# microcontroller code
/firmware/                   @Saikiran-Guruprasad
```

Planned packages are folders with a short README and a `COLCON_IGNORE`.

## More

- [CONTRIBUTING.md](CONTRIBUTING.md): how to make a change
- [docs/structure](docs/structure/README.md): where code goes
- [docs/porting](docs/porting/README.md): bringing in existing code
- [docs/can](docs/can/README.md): the CAN architecture
