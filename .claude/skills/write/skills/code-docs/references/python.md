# Python

PEP 257 docstrings with Google style sections. Units and signs go in the prose.

A docstring opens with a one-sentence summary, then a blank line before more text. Sections are `Args:`,
`Returns:`, `Raises:` and `Example:`. A constant or field takes a trailing `# unit, meaning` comment.

## Module

For main files:

```python
"""Watch the pack voltage on power/voltage and publish a low battery warning.

Run: ros2 run rover_power battery_monitor
"""
```

## Class

```python
class LowVoltageLatch:
    """The low battery rule: warns at once, clears after the voltage stays good.

    The warning clears once every sample for `clear_hold` seconds is at or above `limit`.

    Example:
        >>> latch = LowVoltageLatch(limit=22.0, clear_hold=5.0)
        >>> latch.update(volts=21.5, now=10.0)
        True
        >>> latch.update(volts=23.0, now=12.0)  # inside the hold
        True
        >>> latch.update(volts=23.0, now=15.0)
        False
    """

    def __init__(self, limit, clear_hold):
        self._limit, self._clear_hold = limit, clear_hold  # V, s
        self._low = False
        self._bad_at = 0.0  # s

    @property
    def low(self):
        """Whether the warning is on."""
        return self._low

    def update(self, volts, now):
        """Take a sample in V at time `now` in s and return whether the warning is on."""
        if volts < self._limit:
            self._low, self._bad_at = True, now
        elif now - self._bad_at >= self._clear_hold:
            self._low = False
        return self._low
```

A class that only carries a result says what produces it: "Returned by `Fit.solve`; see its example."

## Data class and method sections

A plain data class shows construction and one use. A method adds the sections its summary leaves open.

```python
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class PackSpec:
    """Cell count and per cell limit of one pack.

    Example:
        >>> PackSpec(cells=6, cell_low=3.5).low_voltage
        21.0
    """

    cells: int  # cells in series
    cell_low: float  # V, warn below this

    def __post_init__(self):
        if not (self.cells > 0 and self.cell_low > 0):
            raise ValueError(f"cells and cell_low must be above zero, got {self}")

    @property
    def low_voltage(self):
        """Pack warning limit in V."""
        return self.cells * self.cell_low

    def changed(self, settings):
        """Copy this pack with some values changed.

        Args:
            settings: Values by field name, such as {"cells": 4}.

        Returns:
            A new pack, and this one stays as it is.

        Raises:
            ValueError: A value is zero or negative.

        Example:
            >>> PackSpec(cells=6, cell_low=3.5).changed({"cells": 4})
            PackSpec(cells=4, cell_low=3.5)
        """
        return replace(self, **settings)
```

A property reads as a value: `"""Joint speed at full duty and zero load, rad/s."""`

## Node classes

The example builds the node and calls a callback directly, so the result is the same on every run. A node that
drives hardware takes a fake through its constructor. The test that runs the example starts `rclpy` with the
package's parameter file.

```python
from rclpy.constants import S_TO_NS
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32

from my_robot.params import RequiredParameters


class BatteryMonitorNode(Node):
    """Warns when the pack voltage is low, holding the latched state.

    Example:
        >>> node = BatteryMonitorNode()
        >>> node.on_voltage(Float32(data=21.0))
        >>> node.low
        True
        >>> _ = node.destroy_node()
    """

    def __init__(self):
        super().__init__("battery_monitor")
        required = RequiredParameters(self, "config/power.yaml")
        self._latch = LowVoltageLatch(
            limit=required.read("low_voltage", Parameter.Type.DOUBLE),
            clear_hold=required.read("clear_hold", Parameter.Type.DOUBLE))
        self.create_subscription(
            Float32, "pack_voltage", self.on_voltage, required.qos("pack_voltage"))

    @property
    def low(self):
        """Whether the low battery warning is on."""
        return self._latch.low

    def on_voltage(self, msg):
        """Take one voltage sample in V."""
        self._latch.update(msg.data, self.get_clock().now().nanoseconds / S_TO_NS)
```

## Prove the examples

The test layers run inside `src/tests/unit/<group>/<package>`, so a test there imports each documented module and runs
its examples. Plain modules go in `test_docstrings.py`:

```python
"""The usage examples of the package are true."""
import doctest

import pytest
from rover_power import latch, pack

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("module", [latch, pack])
def test_examples(module):
    result = doctest.testmod(module)
    assert result.attempted and not result.failed
```

Modules with nodes go in `test_docstrings_ros.py` under `src/tests/ros2/<group>/<package>`, marked `ros`, with the `ros` fixture as a test argument. The
fixture initialises `rclpy` once, on a ROS domain kept apart from a real rover.

Add each newly documented module to the list, then run `./rover test <package>`. For a tool outside a package, run
`python3 -m doctest <file>`.

A class that needs a window or a device copies its example from a test that uses a fake. Compare the two by eye
after each change.
