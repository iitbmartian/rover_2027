# rover_mobility_can

The drive stack on the real rover. `can_adapter` turns raw wheel counts into `mobility/wheel_feedback`, and
`mobility/effort_cmd` into `drive_command` for the electronics CAN nodes. It never opens the CAN bus.
**Nothing here has been run on the rover.**

| Node | Does |
|---|---|
| `can_adapter` | steering filter, wheel speed, PWM and direction. Zero on silence and exit, passes the braking effort on e-stop |
| `elec_fake_wheels` | stands in for the wheel boards and the CAN node on a bench |

The `elec` backend and the fake wheels need the `can_interfaces` messages of the electronics packages in a
sourced workspace. `backend:=dryrun` runs without them and only logs the commands.

## Run

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard   # bench
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"                           # starts disarmed
```

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/real.yaml`. The electronics side, the
checks before every rover test and the open hardware questions are in [`docs/INTERFACE.md`](docs/INTERFACE.md).
