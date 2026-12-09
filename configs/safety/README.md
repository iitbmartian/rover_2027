# configs/safety

The e-stop settings, as ROS parameter files: the `estop` node block. The `estop_timeout` of the drive
nodes is in `configs/mobility/estop_timeout.yaml`. [rover_configs](../../src/config/rover_configs/README.md) finds them
through `ConfigFiles`. `estop.yaml` arrives from `rover_safety/config/` in a later step (plan:
[mobility structure](../../docs/plans/2026-12-09-mobility-structure.md)); until then this folder holds no YAML.

```python
from rover_configs import ConfigFiles

ConfigFiles().path("safety/estop.yaml")
```
