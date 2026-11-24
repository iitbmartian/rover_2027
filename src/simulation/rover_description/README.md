# rover_description

Robot model of the rover: xacro description, meshes and the geometry data used by the simulator.

```bash
xacro $(ros2 pkg prefix rover_description)/share/rover_description/urdf/rover.urdf.xacro \
      controllers_file:=/path/to/controllers.yaml
```

| Argument | Default | Effect |
|---|---|---|
| `sim` | `harmonic` | `harmonic` or `fortress`, selects the Gazebo plugin names |
| `mass_scale` | `1.0` | Scales the body masses and inertias. The three sensors keep their own masses |
| `mesh_collision` | `false` | Use the mesh as collision shape on the chassis, rockers and knuckles |
| `ros2_control` | `true` | `false` leaves out the hardware interface, for RViz |
| `controllers_file` | none | ros2_control parameters, required when `ros2_control` is true |
| `suspension` | `torque` | `torque`: rockers held by constraint torques from a node. `mimic`: held by `<mimic>` joints, Bullet-Featherstone only |

Frames: `base_footprint` on the ground, `base_link` 0.7225 m above it (x forward, y left, z up), `chassis_link`
the CAD frame (x back, y up, z left).

## Contents

| Path | |
|---|---|
| `urdf/rover.urdf.xacro` | entry file |
| `urdf/rover_body.xacro` | links, joints, masses and collisions. Generated, do not edit |
| `urdf/rover_sensors.xacro` | IMU, 3D lidar, RGBD camera |
| `urdf/gazebo_extensions.xacro` | Gazebo contact properties, ground-truth odometry, ros2_control plugin |
| `urdf/rover_ros2_control.xacro` | ros2_control interfaces |
| `config/rover_kinematics.yaml` | wheel stations, suspension ratios. Generated, do not edit |
| `meshes/` | STL parts, stored with Git LFS |
| `tools/` | generators for the two generated files |

## Regenerating

`tools/derive_ratios.py` and `tools/generate_description.py` read the original SolidWorks URDF export, which is not in
this repository:

```bash
python3 tools/derive_ratios.py --urdf <export.urdf>
python3 tools/generate_description.py --urdf <export.urdf>
```

## Notes

Masses (about 108 kg in total, CAD default density), joint limits and damping are simulation values and have not
been measured on the rover.

```bash
colcon test --packages-select rover_description
```
