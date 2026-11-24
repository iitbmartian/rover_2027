# rover_description

Robot model of the four-wheel-steer rocker-differential rover: the xacro description, the meshes, the
geometry data (`config/rover_kinematics.yaml`) and the tools that derive them from the CAD export.

- **Group:** simulation
- **Owner:** Ram
- **Topics:** none, this package is data. `contract/rover_description.yaml` is empty on purpose.
- **Tests:** `colcon test --packages-select rover_description` expands the model in six variants, parses it
  with `check_urdf`, and checks meshes, joints, limits, mass scaling and the geometry file.

## Use

```bash
xacro $(ros2 pkg prefix rover_description)/share/rover_description/urdf/rover.urdf.xacro \
      controllers_file:=/path/to/controllers.yaml
```

| Argument | Default | Effect |
|---|---|---|
| `sim` | `harmonic` | `harmonic` or `fortress`, picks Gazebo plugin names only |
| `mass_scale` | `1.0` | scales every body mass and inertia in `rover_body.xacro`, the three sensors keep their own masses |
| `mesh_collision` | `false` | `true` restores the exporter's mesh collision on the chassis, rockers and knuckles |
| `ros2_control` | `true` | `false` removes the hardware interface, for RViz only |
| `controllers_file` | empty | ros2_control parameters yaml, required when `ros2_control` is true |
| `suspension` | `torque` | `torque`: the four rockers are held by constraint torques from a node. `mimic`: held by `<mimic>` joints, Bullet-Featherstone physics only |

Frames: `base_footprint` on the ground, `base_link` 0.7225 m above it (x forward, y left, z up), `chassis_link`
the CAD frame (x back, y up, z left).

## Files

| Path | What |
|---|---|
| `urdf/rover.urdf.xacro` | entry file, frames and includes |
| `urdf/rover_body.xacro` | links, joints, masses, collisions, generated from the CAD export, do not edit by hand |
| `urdf/rover_sensors.xacro` | IMU, 3D lidar and RGBD camera |
| `urdf/gazebo_extensions.xacro` | Gazebo only: contact properties, ground-truth odometry, ros2_control plugin |
| `urdf/rover_ros2_control.xacro` | ros2_control hardware interface for the eight driven joints and the rockers |
| `config/rover_kinematics.yaml` | geometry and suspension ratios derived from the CAD, generated, do not edit by hand |
| `meshes/` | 22 STL parts |
| `tools/derive_ratios.py`, `tools/generate_description.py` | regenerate the two generated files from the CAD URDF |

## Regenerating from the CAD export

The generators need the original SolidWorks URDF export. It is not kept in this repository, ask the mechanical
team for it. Both tools take it as a required `--urdf` argument.

```bash
python3 tools/derive_ratios.py --urdf <original.urdf>
python3 tools/generate_description.py --urdf <original.urdf>
```

## Placeholder values

Masses are as exported (about 108 kg in total), which is almost certainly CAD default density and not the real
rover. Use `mass_scale` to correct them. Joint effort and velocity limits and the damping values are set for
simulation. None of these have been measured on the real rover.

## Not measured

Real inertia and friction of the steering knuckles, the real mass, the suspension on real terrain.
