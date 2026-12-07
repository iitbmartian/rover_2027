# Frames and tf2

## Conventions (REP 103, REP 105)

| Subject | Rule |
|---|---|
| Units | metre, kilogram, second, radian |
| Body axes | x forward, y left, z up, right handed |
| Geographic axes | east, north, up. Yaw is zero facing east and grows counter-clockwise |
| Camera optical frame | suffix `_optical`: z forward, x right, y down |
| Rotations | quaternion first; fixed-axis roll, pitch, yaw for people |

| Frame | Meaning |
|---|---|
| `base_link` | rigidly attached to the robot base, at any convenient point |
| `odom` | world fixed, continuous, drifts without bound. Use for local control |
| `map` | world fixed, low drift, may jump. Use for global goals |
| `earth` | ECEF origin, for several maps |

The chain is `map` to `odom` to `base_link`. A frame has one parent, so a localizer reads `odom` to `base_link`
and publishes the correction `map` to `odom`.

`base_footprint` is a common extra frame under the robot at ground height. It is a convention outside these two
REPs. Pick one base frame and give the same name to every node that has a base frame parameter.

## Who publishes

| Source | Topic | Use for |
|---|---|---|
| `robot_state_publisher` | `/tf_static` for fixed joints, `/tf` for moving joints | everything in the URDF |
| `static_transform_publisher` | `/tf_static` | a mount measured outside the URDF |
| `TransformBroadcaster` in a node | `/tf` | a pose the node estimates |

```bash
ros2 run tf2_ros static_transform_publisher --x 0.2 --y 0 --z 0.3 --yaw 0 --pitch 0 --roll 0 \
  --frame-id base_link --child-frame-id lidar_link
```

## Looking up

`lookup_transform(target, source, time)` returns the transform that takes data in `source` into `target`.

| Time argument | Meaning |
|---|---|
| `Time()` (zero) | the latest transform available |
| the data's `header.stamp`, with a timeout | where the frames were when the data was taken. Use for sensor data |
| bare `now()` | usually fails with extrapolation into the future, because transforms arrive late |

```python
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import TransformException


class ScanNode(Node):
    def on_scan(self, scan):
        try:
            transform = self._tf_buffer.lookup_transform(
                'odom', scan.header.frame_id, scan.header.stamp, timeout=Duration(seconds=0.1))
        except TransformException as error:
            self.get_logger().warning(f'No odom transform for the scan, skipping it: {error}')
            return
        self._project(scan, transform)
```

Create the buffer and listener once, in the constructor. A listener that has just started has an empty buffer.
A blocking timeout inside a callback needs the listener on its own thread (`spin_thread=True`), see
[executors](../../nodes/references/executors.md). Keep tf2 calls in the node and pass plain poses into the logic
([python-node](../../nodes/references/python-node.md)).

## Tools

```bash
ros2 run tf2_ros tf2_echo map base_link            # one transform, live
ros2 run tf2_ros tf2_monitor odom base_link        # chain, delay and rate
ros2 run tf2_tools view_frames                     # frames_<time>.pdf of the whole tree
ros2 topic echo /tf_static --qos-durability transient_local --qos-reliability reliable
```

In a namespaced robot, add `--ros-args -r /tf:=tf -r /tf_static:=tf_static` when the nodes remap them.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| `frame does not exist` | `view_frames`; spelling; a leading `/` | publish the frame or correct the name |
| two trees, "not part of the same tree" | `view_frames` shows two roots | start the publisher of the missing link |
| extrapolation into the future | `tf2_monitor` delay | look up at the data stamp with a timeout, or at zero time |
| extrapolation into the past | data older than the buffer, or mixed clocks | match `use_sim_time`; check the sender's stamp |
| pose jumps between two values | `tf2_monitor` shows two publishers | turn off TF in one of them |
| all lookups fail in simulation | `ros2 topic echo /clock` | set `use_sim_time` on every node and bridge the clock |
| sensor data rotated 90 degrees | optical frame against body frame | add the optical child frame and stamp data with it |
| fixed parts missing for a late tool | durability of its `/tf_static` subscription | subscribe transient local |

## Sources

- [REP 103](https://reps.openrobotics.org/rep-0103/), [REP 105](https://reps.openrobotics.org/rep-0105/)
- [Debugging tf2 problems](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Debugging-Tf2-Problems.html)
- [Using time](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Learning-About-Tf2-And-Time-Cpp.html)

Distilled and rewritten for rover_2027 from the REPs (public domain) and the ROS 2 documentation
([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), by Tully Foote and Mike Purvis (REP 103), Wim Meeussen
(REP 105) and the ROS 2 documentation authors. Changed from the original. Checked 2026-12-07 for Jazzy.
