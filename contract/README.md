# Topic contract

One file per package, `contract/<package>.yaml`. It lists what the package publishes and subscribes
so other packages can code against the interface, and `tools/contract_check.py` checks the files.

```yaml
package: cmd_vel_to_drive
status: planned          # planned | active | deprecated
subscribes:
  - topic: cmd_vel
    type: geometry_msgs/msg/Twist
    frame: base_footprint
    qos: reliable, depth 10
publishes:
  - topic: drive_command
    type: rover_msgs/msg/DriveCommand
    rate_hz: 20
```

Packages use relative topic names, and launch files in `src/bringup` remap them.
