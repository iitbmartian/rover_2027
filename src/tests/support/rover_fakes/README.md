# rover_fakes

Stand-ins for hardware, for tests and bench checks. It sits in the `tests` group, reads `mobility.launch.py` of `rover_bringup` for the
mock stack, and has three launch files that start only fakes or the mock drive stack.

| Launch file | Starts |
|---|---|
| `mock.launch.py` | the drive stack of `rover_bringup` `mobility.launch.py` with `wheel_boards` and `mock_adapter` as the wheel board emulator (`domain` is `mock`) |
| `bench.launch.py` | the real rover's drive stack (`wheel_boards`), the board nodes `fr_board` ... `bl_board` and `fake_wheels` |
| `fakes.launch.py` | one fake alone: `node:=mock_adapter` (default) or `node:=fake_wheels` |

## Fake wheel boards

| Stand-in | For | File |
|---|---|---|
| `FakeWheelBoard` | one board on the CAN bus: heartbeat reply, motors and their timeout, sensor and limit frames | `rover_fakes/wheels/wheel_board.py` |
| `fake_wheels` | the CAN driver and the four boards: reads `can/<w>/tx`, sends `can/<w>/rx` | `rover_fakes/wheels/fake_wheels_node.py` |

`fake_wheels` answers heartbeat requests as the firmware does, takes the motors frame with its 200 ms
timeout, sends the sensors frame at the board period and a limit frame on a change, so the real board
nodes of `rover_can_boards` and `wheel_boards` run on it. The CAN tests put `FakeWheelBoard` on `vcan0`
through `src/tests/support/fakes/firmware_boards.py`.

## Mock wheel board emulator

`mock_adapter` stands in for the four wheel boards: it takes `hw/<w>/command` (`Stm32BoardCommand`, motor1
steering duty, motor2 drive duty; a command older than `command_timeout`, 0.2 s, counts as zero) and publishes
`hw/<w>/state` (`Stm32BoardState`: `motor1.angle` steering rad, `motor2.velocity` wheel rad/s) and
`hw/<w>/health` (ready), the topics of the real board nodes. `wheel_boards` of `rover_drive_control` runs above it,
as on every target, and gives `mobility/wheel_feedback` and `mobility/joint_states`. Each joint is a DC motor
driving an inertia with friction. It shows that the pipeline works; it is not the rover's physics.

## Run

```bash
rover build rover_fakes
ros2 launch rover_fakes mock.launch.py input:=keyboard      # arguments of mobility.launch.py
ros2 launch rover_fakes mock.launch.py publish_odom:=true   # as the system check mobility runs it
ros2 launch rover_fakes bench.launch.py                     # wheel_boards and the board nodes on fake wheel boards
ros2 launch rover_fakes fakes.launch.py node:=fake_wheels   # one fake alone
```

The mock stack starts the brake released, so the rover moves on the first command. `fakes.launch.py` takes `params`,
`late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`.

| Task | File |
|---|---|
| the motor simulation node | `rover_fakes/mock/mock_adapter_node.py` |
| its settings: noise, encoder counts, shaping | `config/mock_drive.yaml` |
| the launch files | `launch/` |

Topics: `hw/<w>/command` (mock adapter) and `can/<w>/tx` (fake wheels, one per wheel: fr, fl, br, bl) in,
`hw/<w>/state`, `hw/<w>/health` (mock adapter) and `can/<w>/rx` (fake wheels) out, with types and QoS in [`contract.yaml`](contract.yaml).

## Test

```bash
rover test rover_fakes
```

Suites: `src/tests/ros2/support/rover_fakes` (fake wheels, mock adapter, wheel board). `src/tests/ros2/system/mobility`
starts `mock.launch.py` as real processes.
