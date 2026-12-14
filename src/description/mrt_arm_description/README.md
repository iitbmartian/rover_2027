# `mrt_arm_description`

Gazebo-compatible ROS 2 (`ament_cmake`) URDF description package for the **MRT Robotic Arm**, generated from `new_arm_assem_1.STEP`.

All units are **SI** (meters, kilograms, radians, seconds). Internal gears, bearings, pins, shims, and fasteners (410 CAD features) were removed while preserving outer gearbox housings, the elbow pulley-belt system, simplified differential wrist gear geometry, and the linear gripper.

---

## Package Layout

```text
mrt_arm_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── mrt_arm_controllers.yaml      # ros2_control controller definitions
├── launch/
│   ├── display.launch.py             # RViz2 + joint_state_publisher_gui
│   └── gazebo.launch.py              # Gazebo Sim (ros_gz_sim) + spawners + differential_wrist_node
├── meshes/
│   ├── visual/*.stl                  # High-detail visual meshes (m, link-local frame)
│   └── collision/*.stl               # Decimated collision meshes (m, link-local frame)
├── scripts/
│   └── differential_wrist_node.py    # 2-input worm -> pitch/roll differential kinematics node
└── urdf/
    ├── mrt_arm.urdf                  # Standalone expanded URDF (works without xacro)
    ├── mrt_arm.urdf.xacro            # Modular Xacro entry point
    └── mrt_arm_gazebo.xacro          # Gazebo materials, ros2_control, DifferentialTransmission
```

---

## Kinematic Tree

```text
world
 └── [world_to_base] (fixed, xyz="0 0 0.095", rpy="π 0 0")
      └── base_link
           └── [linear_base_joint] (prismatic, +X)
                └── linear_carriage_link
                     └── [shoulder_pitch_joint] (revolute, +X)
                          └── upper_arm_link
                               └── [elbow_pitch_joint] (revolute, +X)
                                    └── forearm_link
                                         ├── [wrist_left_worm_joint] (continuous, roll axis)
                                         │    └── wrist_left_worm_link
                                         ├── [wrist_right_worm_joint] (continuous, roll axis)
                                         │    └── wrist_right_worm_link
                                         └── [wrist_pitch_joint] (revolute, +X)
                                              └── wrist_pitch_link
                                                   └── [wrist_roll_joint] (continuous, roll axis)
                                                        └── gripper_base_link
                                                             └── [gripper_joint] (prismatic, +X)
                                                                  └── gripper_moving_jaw_link
```

> **Note on `world_to_base` orientation:** In the original SolidWorks STEP file, the linear base sits at `Z ≈ 1.76 m` with the arm hanging downward (`-Z`). `world_to_base` applies `rpy="3.14159265 0 0"` at `z = 0.095 m` so the linear base rests right above `z = 0` and the arm extends upward (`+Z`).

---

## Links (Bodies)

Total robot mass: **9.117 kg** (computed from CAD solid volumes at `2000 kg/m³` effective density). All CoM and inertia tensors (`kg·m²`) are expressed in each link's local frame about its CoM.

| Link | Mass (kg) | CoM `(x, y, z)` (m) | Inertia `(ixx, iyy, izz, ixy, ixz, iyz)` (kg·m²) | Mechanical Contents |
| :--- | :---: | :--- | :--- | :--- |
| `world` | — | — | — | Fixed world reference frame (`z = 0` ground plane). |
| `base_link` | `1.70036` | `(-0.098056, 0.069938, 0.009212)` | `(0.00465499, 0.08179937, 0.08253094, 0.00272437, -0.00347397, 0.00180031)` | Fixed linear base frame: twin MGN9 rails, ball screw, end mounts, KP08 pillow blocks, motor plate, limit switch. |
| `linear_carriage_link` | `1.46524` | `(-0.068706, 0.015667, -0.052762)` | `(0.00385474, 0.00930889, 0.00885508, -0.00095704, -0.00183905, -0.00046259)` | Sliding carriage (`BASE_TABLE_NEW`, 152.75 mm wide), MGN9 blocks, KP002_15, **shoulder planetary & cycloidal gearbox housings** (no internal gears; includes smooth 10 mm planetary outer ring), brake & BLDC mount. |
| `upper_arm_link` | `1.50159` | `(-0.012853, 0.000145, -0.224885)` | `(0.04242579, 0.04309988, 0.00438665, -1.36e-06, 0.00223873, -6.184e-05)` | Upper arm side plates (500 mm shoulder-to-elbow), **elbow cycloidal housing** (no internal gears), **pulley-belt system** (35 mm drive pulley, idler pulley, simplified timing belt runs). |
| `forearm_link` | `2.66171` | `(0.000767, 0.320619, 0.063365)` | `(0.06089388, 0.01211339, 0.06495473, 9.406e-05, -0.00125526, -0.01082883)` | 75 mm elbow pulley, C-channel brackets, forearm tube, `Wrist_Base`, dual 24 V wrist motors + worm-gear mounting brackets, simplified helical & side bevel gear cylinders/cones. |
| `wrist_left_worm_link` | `0.08966` | `(-0.0, 0.000154, -0.000785)` | `(4.662e-05, 1e-05, 4.45e-05, 0.0, 0.0, -7.25e-06)` | Left single-start input worm gear (with axial key indicator for visual rotation). |
| `wrist_right_worm_link` | `0.08966` | `(-0.0, 0.000154, -0.000785)` | `(4.662e-05, 1e-05, 4.45e-05, 0.0, 0.0, -7.25e-06)` | Right single-start input worm gear (with axial key indicator for visual rotation). |
| `wrist_pitch_link` | `0.10452` | `(-1e-06, 0.008311, 0.00163)` | `(3.685e-05, 0.00011822, 0.00012569, 0.0, 0.0, -1.52e-06)` | Differential wrist U-shaped pitch yoke (`Fork_Gripper`) and cross shaft (`shaft original`). |
| `gripper_base_link` | `1.30833` | `(-0.017886, 0.049742, 0.013502)` | `(0.00409619, 0.00459282, 0.00710334, -0.00053957, 1.953e-05, -0.00050295)` | Simplified 33-tooth output bevel gear, 6-conductor slip ring body, stationary gripper jaw, LM guide rail, lead screw, MG995 & TT motor bodies. |
| `gripper_moving_jaw_link` | `0.19629` | `(0.001512, 0.065409, 0.01283)` | `(0.00038767, 3.865e-05, 0.00037483, -1.449e-05, -2.84e-06, -6.856e-05)` | Linear moving gripper jaw (`gripper 3`), LM carriage block, lead screw nut. |

---

## Joints

| Joint | Type | Parent → Child | Origin `xyz` (m) | Origin `rpy` (rad) | Axis | Limits `(lower, upper, effort, velocity)` | Dynamics `(damping, friction)` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `world_to_base` | `fixed` | `world` → `base_link` | `0 0 0.095` | `3.14159265 0 0` | — | — | — |
| `linear_base_joint` | `prismatic` | `base_link` → `linear_carriage_link` | `0 0 0` | `0 0 0` | `1 0 0` | `[-0.22, 0.18]` m, `200.0` N, `0.3` m/s | `5.0`, `0.5` |
| `shoulder_pitch_joint` | `revolute` | `linear_carriage_link` → `upper_arm_link` | `0 0 -0.07676` | `0 0 0` | `1 0 0` | `[-1.5708, 1.5708]` rad, `150.0` N·m, `1.5` rad/s | `2.0`, `0.3` |
| `elbow_pitch_joint` | `revolute` | `upper_arm_link` → `forearm_link` | `0 0 -0.50000` | `0 0 0` | `1 0 0` | `[-2.0, 2.0]` rad, `100.0` N·m, `2.0` rad/s | `1.5`, `0.2` |
| `wrist_pitch_joint` | `revolute` | `forearm_link` → `wrist_pitch_link` | `0.00092 0.42893 0.08472` | `0 0 0` | `1 0 0` | `[-1.5708, 1.5708]` rad, `43.56` N·m, `1.7` rad/s | `0.5`, `0.1` |
| `wrist_roll_joint` | `continuous` | `wrist_pitch_link` → `gripper_base_link` | `0 0.03958 0.00776` | `0 0 0` | `0.0 0.981304 0.192466` | `53.24` N·m, `1.5` rad/s | `0.3`, `0.05` |
| `gripper_joint` | `prismatic` | `gripper_base_link` → `gripper_moving_jaw_link` | `-0.03926 0.05106 0.01001` | `0 0 0` | `1 0 0` | `[-0.09, 0.02]` m, `20.0` N, `0.2` m/s | `1.0`, `0.1` |
| `wrist_left_worm_joint` | `continuous` | `forearm_link` → `wrist_left_worm_link` | `-0.06609 0.42980 0.04413` | `0 0 0` | `0.0 0.981304 0.192466` | `1.0` N·m, `49.0` rad/s | `0.05`, `0.01` |
| `wrist_right_worm_joint` | `continuous` | `forearm_link` → `wrist_right_worm_link` | `0.06820 0.41441 0.12263` | `0 0 0` | `0.0 0.981304 0.192466` | `1.0` N·m, `49.0` rad/s | `0.05`, `0.01` |

---

## Differential Wrist Mechanics & Simulation

In hardware, two 24 V DC motors (468 RPM ≈ 49 rad/s) drive single-start worm gears (`wrist_left_worm_joint`, `wrist_right_worm_joint`) meshing with 30-tooth worm wheels (`g_w = 30`). Each worm wheel is coaxial with a 27-tooth side bevel gear driving a central 33-tooth output bevel gear (`g_B = 33 / 27 ≈ 1.2222`) routed around a 6-conductor slip ring.

$$\theta_{\text{pitch}} = \frac{\theta_r + \theta_l}{2 g_w} = \frac{\theta_r + \theta_l}{60} \quad (30{:}1)$$

$$\theta_{\text{roll}} = \frac{1}{g_B} \cdot \frac{\theta_r - \theta_l}{2 g_w} = \frac{27}{33} \cdot \frac{\theta_r - \theta_l}{60} \quad (36.67{:}1)$$

- **Same direction & speed** ($\theta_r = \theta_l$): `wrist_pitch_joint` pitches; `wrist_roll_joint` stays stationary.
- **Opposite direction & speed** ($\theta_r = -\theta_l$): `wrist_roll_joint` rotates the gripper continuously; `wrist_pitch_joint` stays stationary.

Because URDF is a kinematic tree (and static URDF viewers do not evaluate 2-input `<transmission>` tags), [differential_wrist_node.py](scripts/differential_wrist_node.py) implements this exact coupling at runtime in ROS 2 / Gazebo:
- Subscribes to `/wrist_worm_commands` (`std_msgs/Float64MultiArray` `[left_rad, right_rad]`) or `/wrist_worm_velocities` (`[left_rad_s, right_rad_s]`).
- Publishes synchronized trajectories to `/wrist_controller/joint_trajectory` for `wrist_left_worm_joint`, `wrist_right_worm_joint`, `wrist_pitch_joint`, and `wrist_roll_joint`.

---

## `ros2_control` Controllers

Configured in [config/mrt_arm_controllers.yaml](config/mrt_arm_controllers.yaml) (`100 Hz`, `gz_ros2_control/GazeboSimSystem`):
- `joint_state_broadcaster`: publishes `/joint_states`.
- `arm_controller` (`JointTrajectoryController`): `linear_base_joint`, `shoulder_pitch_joint`, `elbow_pitch_joint`.
- `wrist_controller` (`JointTrajectoryController`): `wrist_left_worm_joint`, `wrist_right_worm_joint`, `wrist_pitch_joint`, `wrist_roll_joint`.
- `gripper_controller` (`JointTrajectoryController`): `gripper_joint`.

---

## Build & Run (ROS 2 + Gazebo Sim)

```bash
colcon build --packages-select mrt_arm_description
source install/setup.bash

# RViz2 visualization with joint sliders
ros2 launch mrt_arm_description display.launch.py

# Gazebo Sim + ros2_control + differential wrist simulator
ros2 launch mrt_arm_description gazebo.launch.py
```

### Example: Command Differential Wrist via Worm Inputs
```bash
# Pitch wrist (both worms same direction & speed)
ros2 topic pub --once /wrist_worm_commands std_msgs/msg/Float64MultiArray "{data: [15.0, 15.0]}"

# Roll gripper (worms opposite directions)
ros2 topic pub --once /wrist_worm_commands std_msgs/msg/Float64MultiArray "{data: [-15.0, 15.0]}"
```
