# URDF and xacro

## Model parts

| Element | Holds | Needed for |
|---|---|---|
| `link/visual` | shape or mesh | display |
| `link/collision` | simple shape or low-polygon mesh | contact and self-collision |
| `link/inertial` | mass (kg), inertia (kg m^2), centre of mass | every simulated link |
| `joint` | type, parent, child, origin, axis, limits | TF and motion |
| `joint/dynamics` | damping, friction | simulation realism |
| `ros2_control` | command and state interfaces | [ros2-control.md](ros2-control.md) |
| `gazebo` | simulator plugins, sensors, friction | [gazebo.md](gazebo.md) |

The links form one tree with one root. Mesh paths use `package://<package>/meshes/<file>`.

## Inertia

Compute it from the shape and mass. For a solid box with sides x, y, z: `ixx = m (y² + z²) / 12`, and the same
pattern for the other axes. About `1e-3` suits an unknown mid-sized link. The identity matrix is far too large
(a 600 kg box of 0.1 m side). Zero or near-zero inertia can collapse the simulated model onto the origin without
a warning.

## xacro

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="demo_bot">
  <xacro:arg name="use_sim" default="false"/>
  <xacro:property name="wheel_radius" value="0.10"/>
  <link name="base_link"/>

  <xacro:macro name="wheel" params="side reflect">
    <link name="${side}_wheel_link"/>
    <joint name="${side}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${side}_wheel_link"/>
      <origin xyz="0 ${reflect * 0.2} ${wheel_radius}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
    </joint>
  </xacro:macro>

  <xacro:wheel side="left" reflect="1"/>
  <xacro:wheel side="right" reflect="-1"/>
</robot>
```

Add `<visual>`, `<collision>` and `<inertial>` to each link of a real model.

| Feature | Form |
|---|---|
| constant and maths | `<xacro:property>`, `${...}` |
| macro with a block | `params="name *shape"`, `<xacro:insert_block name="shape"/>` |
| argument | `<xacro:arg>`, read as `$(arg use_sim)` |
| condition | `<xacro:if value="$(arg use_sim)">` |
| include | `<xacro:include filename="$(find my_description)/urdf/wheels.xacro"/>` |

A misspelled macro call passes silently into the output, so inspect the expanded file.

When a script generates part of a model, edit the script or its inputs and regenerate. A header in the generated
file names the script.

## Loading in launch

```python
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


class ModelLaunch:
    def description(self):
        model = PathJoinSubstitution(
            [FindPackageShare('demo_description'), 'urdf', 'demo_bot.urdf.xacro'])
        robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)
        publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        )
        return LaunchDescription([publisher])


def generate_launch_description():
    return ModelLaunch().description()
```

`value_type=str` stops launch from parsing the XML as YAML. `robot_state_publisher` publishes the description on
`/robot_description`, latched.

## Check

```bash
xacro demo_bot.urdf.xacro use_sim:=true > /tmp/demo_bot.urdf
check_urdf /tmp/demo_bot.urdf          # package liburdfdom-tools: prints the link tree
```

## Faults

| Symptom | Check | Fix |
|---|---|---|
| moving parts absent from TF | `ros2 topic echo /joint_states` | start a joint state source; joint names must match |
| model sinks, flies or explodes in simulation | inertia, overlapping collisions | realistic inertia; separate the collision shapes |
| mesh shows in RViz and is absent in Gazebo | mesh path, `GZ_SIM_RESOURCE_PATH` | install `meshes/` and export the path ([gazebo.md](gazebo.md)) |
| mesh 1000 times too large | export units | export in metres or set `scale` |
| launch fails on the description parameter | the `Command` wrapper | `ParameterValue(..., value_type=str)` |
| `$(find ...)` fails | package sourced and installed | build, source, check `install(DIRECTORY urdf ...)` |

## Sources

- [URDF tutorials](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/URDF-Main.html), including
  [xacro](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Using-Xacro-to-Clean-Up-a-URDF-File.html) and
  [physical properties](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Adding-Physical-and-Collision-Properties-to-a-URDF-Model.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by the ROS 2 documentation authors. Changed from the
original. Checked 2026-12-07 for Jazzy.
