# configs/safety

The brake settings, as ROS parameter files: the `brake` node block.
[rover_configs](../../src/config/rover_configs/README.md) finds them through `ConfigFiles`. `brake.yaml` arrives
from `rover_safety/config/` in a later step (plan:
[mobility structure](../../docs/plans/2026-12-09-mobility-structure.md)); until then this folder holds no YAML.

```python
from rover_configs import ConfigFiles

ConfigFiles().path("safety/brake.yaml")
```
