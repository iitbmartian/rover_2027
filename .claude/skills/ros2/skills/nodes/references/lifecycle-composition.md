# Lifecycle and composition

## States

| Primary state | Means |
|---|---|
| unconfigured | created, holds nothing |
| inactive | configured, doing no work |
| active | working |
| finalized | shut down, kept for inspection |

Transitions: configure, activate, deactivate, cleanup, shutdown. A callback returns `SUCCESS`, `FAILURE` (back to
the previous state) or `ERROR`, which runs `on_error`. An exception also leads there. `on_error` releases
everything.

Only managed publishers are switched by the state. Timers, subscriptions and services run in every state, even
unconfigured (run with rclpy on Jazzy): create them on activate, or check the state in each callback.

## rclpy

```python
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.parameter import Parameter
from std_msgs.msg import Float32

from my_robot.params import RequiredParameters  # python-node, params.py

class ReaderNode(LifecycleNode):
    def __init__(self):
        super().__init__("reader")
        required = RequiredParameters(self, "config/reader.yaml")
        self._port = required.read("port", Parameter.Type.STRING, read_only=True)
        self._period = required.read("period", Parameter.Type.DOUBLE, read_only=True)  # s
        self._qos = required.qos("sensor_reading")
        self._pub = None
        self._device = None
        self._timer = None

    def on_configure(self, state):
        self._pub = self.create_lifecycle_publisher(Float32, "sensor_reading", self._qos)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self._device = open(self._port, "rb")
        self._timer = self.create_timer(self._period, self.publish_reading)
        return super().on_activate(state)

    def publish_reading(self):
        self._pub.publish(Float32(data=1.0))

    def on_deactivate(self, state):
        self._release()
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self.destroy_publisher(self._pub)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._release()
        return TransitionCallbackReturn.SUCCESS

    def _release(self):
        if self._device:
            self.destroy_timer(self._timer)
            self._device.close()
            self._device = None
```

Call `super().on_activate(state)` and `super().on_deactivate(state)`: they switch the managed publishers. A
hardware driver commands its safe state in `_release`.

## rclcpp

Derive from `rclcpp_lifecycle::LifecycleNode` (package `rclcpp_lifecycle`).

```cpp
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ReaderNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  ReaderNode()
  : LifecycleNode("reader") {}

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    // open the device here
    return LifecycleNode::on_activate(state);  // switches managed publishers on
  }
};
```

## Driving the transitions

| Driver | How |
|---|---|
| launch | `launch_ros.actions.LifecycleNode(..., namespace="", autostart=True)` takes it to active |
| manager node | calls `<node>/change_state` (`lifecycle_msgs/srv/ChangeState`) in order |
| person | below |

```bash
ros2 lifecycle get /reader
ros2 lifecycle list /reader          # transitions available now
ros2 lifecycle set /reader deactivate
```

`autostart` was run with `launch_ros` 0.26.13; an older Jazzy install may lack it.

## Composition

Write a component ([cpp-node](cpp-node.md)) and choose the process layout in launch.

| Container (`rclcpp_components`) | Executor |
|---|---|
| `component_container` | one single-threaded for all |
| `component_container_mt` | one multi-threaded for all |
| `component_container_isolated` | one per component |

```python
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


class ComposedLimitersLaunch:
    """Two speed limiters in one container."""

    CONTAINER = "drive_container"

    def __init__(self, names):
        self._names = names  # {"left": {placeholder: name}, ...} from config/names.yaml

    def description(self):
        container = ComposableNodeContainer(
            name=self.CONTAINER, namespace="", package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[self._limiter("left")], output="screen",
        )
        load = LoadComposableNodes(
            target_container=self.CONTAINER,
            composable_node_descriptions=[self._limiter("right")],
        )
        return LaunchDescription([container, load])

    def _limiter(self, side):
        params = PathJoinSubstitution([FindPackageShare("my_robot"), "config", "speed_limit.yaml"])
        return ComposableNode(
            package="my_robot", plugin="my_robot::SpeedLimiterNode", name=side,
            parameters=[params], remappings=list(self._names[side].items()),
            extra_arguments=[{"use_intra_process_comms": True}],
        )


def generate_launch_description():
    path = os.path.join(get_package_share_directory("my_robot"), "config", "names.yaml")
    with open(path, encoding="utf-8") as file:
        names = yaml.safe_load(file)
    return ComposedLimitersLaunch(names).description()
```

The [config file](cpp-node.md#config-configspeed_limityaml) serves both, and `config/names.yaml` maps `speed_command` and `limited_speed_command`
under `left` and `right`
([names](names.md)). `ComposableNodeContainer` starts the container; `LoadComposableNodes` adds to a running one.

```bash
ros2 component types
ros2 run rclcpp_components component_container
ros2 component load /ComponentManager my_robot my_robot::SpeedLimiterNode -e use_intra_process_comms:=true
ros2 component list
ros2 component unload /ComponentManager 1
```

A crash in one component ends the container and all in it. Keep an independent safety stop in its own process.

## Intra-process delivery

Set `use_intra_process_comms` on both the publishing and the subscribing component. Publishing a
`std::unique_ptr` to a single subscriber can then pass the message without a copy; more owners mean copies.
Check the durability limits before enabling it on a transient local topic (unverified).

## Faults

| Symptom | Check |
|---|---|
| node runs, publishes nothing | `ros2 lifecycle get`: it may be unconfigured or inactive |
| component not found | registration in CMake; workspace sourced where the container starts |
| a component's constructor throws, and a test shows no clear message | the generated `rclcpp_components` main hides the error: keep the check for `on_configure`, which reports it |
| parameters ignored in a container | give them in the `ComposableNode` entry or the load command |

## Sources

- [Managed nodes design](https://design.ros2.org/articles/node_lifecycle.html), by Geoffrey Biggs and Tully Foote,
  [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)
- [Managing node lifecycles](https://docs.ros.org/en/jazzy/Tutorials/Demos/Managed-Nodes.html)
- [Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html)
- [Composing multiple nodes](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Composition.html)
- [Intra-process communication](https://docs.ros.org/en/jazzy/Tutorials/Demos/Intra-Process-Communication.html)

Distilled and rewritten for rover_2027 from the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Open Robotics and contributors. Examples are new;
changed from the originals. Checked 2026-12-07 for Jazzy.
