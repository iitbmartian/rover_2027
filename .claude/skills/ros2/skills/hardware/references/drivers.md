# Device drivers

## Shape

| Layer | Holds | Tested with |
|---|---|---|
| transport | open, read, write, close, timeouts | the fake or a virtual interface |
| protocol | framing, checksums, scaling, limits | plain unit tests |
| node | parameters, topics, services, diagnostics, lifecycle | a fake transport |

Each layer is a class. The node receives the transport as an object, so a test passes a fake with the same methods.

```python
class MotorLink(Protocol):          # typing.Protocol
    def open(self) -> None: ...
    def send_velocity(self, rad_s: float) -> None: ...
    def read_state(self, timeout_s: float) -> MotorState | None: ...
    def close(self) -> None: ...
```

## Lifecycle

A driver that benefits from ordered bring-up or restart is a lifecycle node
([lifecycle-composition](../../nodes/references/lifecycle-composition.md)).

| Transition | Driver does |
|---|---|
| configure | read parameters, take long-lived resources, create publishers and subscriptions |
| activate | take access to the device, enable output |
| deactivate | send the safe command, disable output |
| cleanup | release everything, back to the fresh state |
| shutdown, error | safe command, then release |

Activation should be quick, so do slow device setup in configure. Something must drive the transitions: a launch
event, a lifecycle manager or an operator.

## Safe state and timeouts

A motor keeps its last command when the sender goes quiet. The robot then drives on with nobody in control. Make
the receiver stop on a command timeout, in the device firmware as well as in the driver.

- Check command age with a monotonic clock. Simulation time can pause.
- Send the safe command at start, on timeout, on a fault, on deactivate and on exit.
- Clamp every command to its limit and reject values that are NaN or infinite.
- Require a fresh command, and re-arming where the system has it, before motion resumes after a fault.
- Exit handlers do not run on `SIGKILL` or power loss. The device timeout covers those.

## Reconnect

1. Treat a read or write error as disconnected: close, report, publish the state.
2. Retry from a timer with a growing delay and an upper bound. Callbacks stay free of sleeps.
3. After reopening, send the safe command first and discard queued old commands.
4. Re-read any device configuration; the board may have reset.

Blocking reads go on their own thread or a short timer with a non-blocking read, see
[executors](../../nodes/references/executors.md). Join the thread before closing the handle it reads.

## Stable names

`/dev/ttyUSB0` and `can0` follow discovery order, so two identical adapters can swap places and commands reach the
wrong device. Select by identity:

- serial: `/dev/serial/by-id/` or a udev rule with a `SYMLINK` on vendor, product and serial number
- CAN: a udev or systemd `.link` rule that names the adapter
- always take the path or interface as a parameter

The user needs access to the device (for serial, usually the `dialout` group). A container needs the device passed
in.

## Diagnostics

Publish `diagnostic_msgs/msg/DiagnosticArray` on `/diagnostics` through `diagnostic_updater`.

```python
from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import Updater
from rclpy.node import Node


class MotorNode(Node):
    def __init__(self):
        super().__init__('motor')
        self._connected = False
        self._age = float('inf')  # s since the last frame
        self._updater = Updater(self)
        self._updater.setHardwareID('demo_motor')
        self._updater.add('link', self.check_link)

    def check_link(self, status):
        if not self._connected:
            status.summary(DiagnosticStatus.ERROR, 'Disconnected, retrying')
        else:
            status.summary(DiagnosticStatus.OK, 'Connected')
        status.add('frame age s', f'{self._age:.2f}')
        return status
```

The parameter `diagnostic_updater.period` sets the period (default 1 s). `diagnostic_aggregator` groups statuses
for an operator view.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| open fails with permission denied | `ls -l` on the device, `id` | group or udev rule |
| works once, then "device busy" | another process holds it | one owner; close on cleanup |
| values wrong by a constant factor or sign | units, byte order | fix in the protocol layer with a test |
| node freezes when unplugged | a read without a timeout | add the timeout |
| old command runs after reconnect | queued commands | discard and require a fresh one |
| crash at shutdown | thread still using a closed handle | stop and join, then close |

## Sources

- [Managed nodes design](https://design.ros2.org/articles/node_lifecycle.html)
- [diagnostics](https://github.com/ros/diagnostics/tree/ros2-jazzy) and
  [diagnostic_updater](https://github.com/ros/diagnostics/tree/ros2-jazzy/diagnostic_updater)

Distilled and rewritten for rover_2027 from the ROS 2 design articles
([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)), by Geoffrey Biggs and Tully Foote, and the diagnostics
repository (BSD-3-Clause), by the ros diagnostics authors. Changed from the original. Checked 2026-12-07 for Jazzy.
