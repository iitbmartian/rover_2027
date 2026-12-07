# ros2_control

## Parts

| Part | Role |
|---|---|
| controller manager | runs the loop: read hardware, update controllers, write hardware |
| hardware component | pluginlib library of type System, Actuator or Sensor |
| interface | one named value, `<joint>/<type>`, such as `left_wheel_joint/velocity` |
| command interface | writable, claimed by one active controller at a time |
| state interface | readable, shared by any number of controllers |
| controller | plugin with its own lifecycle: unconfigured, inactive, active |

Use it when several joints need one synchronous control loop with swappable controllers. A device that closes its
own loop and takes a message can stay a plain driver node ([ros2:hardware](../../hardware/SKILL.md)).

## Description and parameters

```xml
<ros2_control name="DemoSystem" type="system">
  <hardware>
    <plugin>mock_components/GenericSystem</plugin>
  </hardware>
  <joint name="left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

Every joint in this block must exist in the URDF. Swap the plugin per target (mock, simulator, device) with a
xacro argument, and keep controller YAML the same.

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    drive_controller:
      type: diff_drive_controller/DiffDriveController
```

Controller settings go under a node block named after the controller. `diff_drive_controller` takes
`geometry_msgs/msg/TwistStamped` on `~/cmd_vel` in Jazzy.

## Starting

`ros2_control_node` is the controller manager for hardware and mocks. It reads the model from the
`robot_description` topic. In Gazebo the `gz_ros2_control` plugin creates the controller manager instead, so a
launch file starts one or the other.

```python
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


class ControlLaunch:
    def description(self):
        yaml = PathJoinSubstitution(
            [FindPackageShare('demo_control'), 'config', 'controllers.yaml'])
        manager = Node(package='controller_manager', executable='ros2_control_node', parameters=[yaml])
        spawner = Node(
            package='controller_manager', executable='spawner',
            arguments=['joint_state_broadcaster', 'drive_controller', '--param-file', yaml])
        return LaunchDescription([manager, spawner])


def generate_launch_description():
    return ControlLaunch().description()
```

The spawner loads, configures and activates. `--inactive` stops before activation. `unspawner` reverses it.

## Commands

```bash
ros2 control list_controllers                  # state of each controller
ros2 control list_hardware_components -v
ros2 control list_hardware_interfaces          # available and claimed
ros2 control list_controller_types
ros2 control set_controller_state drive_controller inactive
ros2 control switch_controllers --deactivate drive_controller --activate position_controller
```

On powered hardware, activating or switching a controller can move joints at once. A person stands clear, holds
the stop and approves the switch.

## Writing a hardware component

| Method | Does |
|---|---|
| `on_init` | read and validate URDF parameters; call the parent `on_init` first |
| `on_configure` / `on_cleanup` | open and close communication |
| `on_activate` / `on_deactivate` | enable and disable actuator power |
| `on_shutdown`, `on_error` | leave the safe state |
| `read` | device to state interfaces |
| `write` | command interfaces to device |

Jazzy exports the interfaces listed in the URDF automatically; access them with `get_state`, `set_state`,
`get_command`, `set_command`. Export the class with `PLUGINLIB_EXPORT_CLASS` and
`pluginlib_export_plugin_description_file(hardware_interface <file>.xml)`.

`read` and `write` run in the control loop: keep them free of blocking I/O, allocation and slow logging. Publish
status from the component's own node (`get_node()`). Initialise commands so that the first `write` after
activation holds still, and give the device its own command timeout.

## Timing

The manager asks for `SCHED_FIFO` priority 50. A user gets that permission through a `realtime` group with
`rtprio` and `memlock` limits. A container needs `--cap-add=sys_nice --ulimit rtprio=99 --ulimit memlock=-1`.
Overrun warnings mean a controller or `read`/`write` takes longer than the period.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| spawner waits for the controller manager | `ros2 node list`; namespace | start the manager or pass `-c <name>` |
| manager waits for the robot description | `ros2 topic info /robot_description` | start `robot_state_publisher` in the same namespace, or remap |
| controller stays unconfigured or load fails | `type` string, package installed | fix the type; see the manager's log |
| activation refused | `list_hardware_interfaces` | free the claimed interface; match joint and interface names |
| active controller, joints still | command topic type and publisher | send the stamped type the controller expects |
| controller deactivates by itself | log for `return_type::ERROR` | fix the hardware read or the controller update |
| time source errors in simulation | `use_sim_time`, `/clock` | see [gazebo.md](gazebo.md) |

## Sources

- [Controller manager](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html)
- [Command line](https://control.ros.org/jazzy/doc/ros2_control/ros2controlcli/doc/userdoc.html)
- [Writing a hardware component](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html)
- [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)

Distilled and rewritten for rover_2027 from ros2_control documentation
([Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)), by the ros-controls project. Changed from the
original. Checked 2026-12-07 for Jazzy.
