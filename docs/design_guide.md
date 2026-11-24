# Design guide

How we apply SOLID here. Short version: logic in plain classes, nodes are thin wrappers, dependencies
come in through the constructor.

```python
class WheelController(Protocol):          # the interface, small
    def step(self, command: DriveCommand, dt: float) -> WheelSetpoints: ...

class MobilityNode(Node):                 # wiring only
    def __init__(self, controller: WheelController, can: CanSender):
        ...
```

- **Single responsibility.** The controller computes, the node talks to ROS, the CAN class frames bytes.
- **Open for extension.** A new drive mode is a new class and a parameter value. The node does not change.
- **Liskov.** Every controller passes the same parametrised contract test.
- **Interface segregation.** `CanSender` and `CanReceiver` are separate small interfaces.
- **Dependency inversion.** The node depends on the interface. `src/bringup` picks the implementation.

Only add an interface when there are two implementations or a test needs a fake.

Python publishers pass floats to float message fields (`0.0`, not `0`). The generated Python type accepts an
integer, then publishing aborts the process, and in a release build it sends wrong values with no error.
