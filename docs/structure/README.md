# How the code is organised

Read these before writing a package, node, launch file or config file.

| Question | Read |
|---|---|
| Which group and package, and what does a package hold? | [layout.md](layout.md) |
| Which folder, how is it named, when is it split? | [folders.md](folders.md) |
| One node or several, topic or service or action, names, QoS, frames, launch? | [nodes.md](nodes.md) |
| Where does a value live, how is it declared, checked and overridden? | [parameters.md](parameters.md) |
| How does a node take parameter changes while it runs, and what stays out of a hardware package? | [live-parameters.md](live-parameters.md) |
| What differs between mock, Gazebo, Unity and the real rover? | [targets.md](targets.md) |
| How is mobility built: the node graph, the topics between controls and joints, the launch files, what stops a motor? | [mobility.md](mobility.md) |
| What is inside each layer of mobility, how do the simulators stand in, and where does each value live? | [mobility-layers.md](mobility-layers.md) |
| How would the arm follow the same shape? | [arm.md](arm.md) |

## Where is what

Every package under `src/`, its group, the launch file that starts its nodes and its README. `rover_bringup` includes
some of these launch files, and a person starts the others beside them. A planned package is a folder with a short README and a
`COLCON_IGNORE`.

| Package | Group | Launch file | README |
|---|---|---|---|
| `rover_msgs` | interfaces | none | [README](../../src/interfaces/rover_msgs/README.md) |
| `rover_description` | description | `description.launch.py` | [README](../../src/description/rover_description/README.md) |
| `rover_node_kit` | common | none, a library | [README](../../src/common/rover_node_kit/README.md) |
| `rover_configs` | config | none, a library | [README](../../src/config/rover_configs/README.md) |
| `rover_can_bus` | hardware/can | `can.launch.py`: drivers, managers and `can_supervisor` of every bus | [README](../../src/hardware/can/rover_can_bus/README.md) |
| `rover_can_boards` | hardware/can | `boards.launch.py`: one board node per board | [README](../../src/hardware/can/rover_can_boards/README.md) |
| `rover_bench` | hardware | `bench.launch.py`: the Bench, the action server `bench/run` that runs one board by hand, real rover only | [README](../../src/hardware/rover_bench/README.md) |
| `rover_health` | hardware | `health.launch.py`: the readers, the managers and the summary | [README](../../src/hardware/rover_health/README.md) |
| `rover_biobox` | hardware | `biobox.launch.py`: `biobox_driver`, the link to the ESP32-CAM of the active box | [README](../../src/hardware/rover_biobox/README.md) |
| `rover_joints` | hardware/joints | `joints.launch.py`: `wheel_joints`, included by `hardware.launch.py`; `rover calibrate sensors` and `rover calibrate filter` open the calibration windows | [README](../../src/hardware/joints/rover_joints/README.md) |
| `rover_joy` | hardware/input | `joy.launch.py` | [README](../../src/hardware/input/rover_joy/README.md) |
| `cameras`, `comms` | hardware | planned | [cameras](../../src/hardware/cameras/README.md), [comms](../../src/hardware/comms/README.md) |
| `rover_drive_control` | controls/mobility | none: `rover_bringup` `mobility.launch.py` starts its nodes | [README](../../src/controls/mobility/rover_drive_control/README.md), [how mobility is built](mobility.md) |
| `rover_drive_kinematics` | controls/mobility | none, a library | [README](../../src/controls/mobility/rover_drive_kinematics/README.md) |
| `rover_drive_joints` | controls/mobility | none, a library | [README](../../src/controls/mobility/rover_drive_joints/README.md) |
| `rover_drive_adapter_kit` | controls/mobility | none, a library; each simulator launches its adapter | [README](../../src/controls/mobility/rover_drive_adapter_kit/README.md) |
| `rover_teleop` | controls/teleop | `teleop.launch.py`: the brake and one input (`input:=keyboard`, `keyboard_terminal`, `joy`, `none`) | [README](../../src/controls/teleop/rover_teleop/README.md) |
| `rover_arm_control` | controls/arm | `arm_nodes.launch.py` | [README](../../src/controls/arm/rover_arm_control/README.md) |
| `rover_arm_kinematics` | controls/arm | none, a library | [README](../../src/controls/arm/rover_arm_kinematics/README.md) |
| `rover_bio_control` | controls/bio | `bio_control.launch.py`: box switching, assay and panorama | [README](../../src/controls/bio/rover_bio_control/README.md), [bio](../../src/controls/bio/README.md) |
| `rover_ekf` | autonomy | `ekf.launch.py`, `gps_fusion.launch.py` | [README](../../src/autonomy/rover_ekf/README.md) |
| `rover_slam` | autonomy | `slam.launch.py` | [README](../../src/autonomy/rover_slam/README.md) |
| `rover_nav2` | autonomy | `navigation.launch.py` | [README](../../src/autonomy/rover_nav2/README.md) |
| `rover_perception` | autonomy | planned | [README](../../src/autonomy/rover_perception/README.md) |
| `rover_gazebo` | simulation | `gazebo.launch.py`, `adapter.launch.py` | [README](../../src/simulation/rover_gazebo/README.md) |
| `gz_ros2_control` | simulation | none, a plugin | [README](../../src/simulation/gz_ros2_control/README.md) |
| `rover_unity` | simulation | `adapter.launch.py`, `endpoint.launch.py` | [README](../../src/simulation/rover_unity/README.md) |
| `rover_motor_model` | simulation | none, a library | [README](../../src/simulation/rover_motor_model/README.md) |
| `rover_bringup` | bringup | `hardware.launch.py` (buses and board nodes), `joints.launch.py` (the model and the joints of one target), `mobility.launch.py` (the controls), `health.launch.py`, `sim.launch.py` (a simulator and its joints) | [README](../../src/bringup/rover_bringup/README.md) |
| `rover_fakes` | tests/support | `mock.launch.py`, `bench.launch.py`, `fakes.launch.py` | [README](../../src/tests/support/rover_fakes/README.md) |
| `rover_test_utils` | tests/support | none, a library | [README](../../src/tests/support/rover_test_utils/README.md) |
| `rover_tests` | tests/support | none, installs the simulator checks | [README](../../src/tests/support/rover_tests/README.md) |

The suites of a package are in `src/tests/<unit|ros2|sim>/<group>/<package>`, as [layout](layout.md) and
[tests](../../src/tests/README.md) say.
