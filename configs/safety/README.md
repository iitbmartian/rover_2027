# configs/safety

This folder holds no YAML. The settings of the brake, the `brake` node block with `holdoff` and `publish_rate`, are in
`config/brake.yaml` of [rover_teleop](../../src/controls/teleop/rover_teleop/README.md#the-brake), which the launch
`teleop.launch.py` loads after `configs/mobility/limits.yaml`.
