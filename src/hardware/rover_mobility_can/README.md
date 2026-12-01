# rover_mobility_can

The drive stack on the real rover. `can_adapter` turns raw wheel counts into `mobility/wheel_feedback`, and
`mobility/effort_cmd` into `drive_command` for `rover_actuation`, which with `rover_can` owns the CAN bus. It never
opens it.
**Nothing here has been run on the rover.**

| Node | Does |
|---|---|
| `can_adapter` | steering filter, wheel speed, PWM and direction. Zero on silence and exit, passes the braking effort on e-stop |
| `elec_fake_wheels` | stands in for the wheel boards and the CAN side on a bench |

Every `encoder_data` sample is used, at the time in its header. `backend:=dryrun` only logs the commands.

## Feedback timing

With `feedback_on_complete`, `wheel_feedback` is published once for every complete set: new motor and sensor data
from all four wheels, so its rate follows the boards (the slower of the two frames). When no set completes for
`feedback_max_wait`, the timer publishes what is fresh at `update_rate`. The timer always sends the commands.
A steering angle is dropped when either part it needs is older than `source_timeout`. A sample stamped more than
`max_stamp_offset` from the node clock is dropped and warned about.

## Run

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard   # bench
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"                           # starts disarmed
```

## Interfaces

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/real.yaml`. The electronics side, the
checks before every rover test and the open hardware questions are in [`docs/INTERFACE.md`](docs/INTERFACE.md).
