# rover_fakes

Stand-ins for hardware, for tests and bench checks.

## Fake wheel boards

| Stand-in | For | File |
|---|---|---|
| `FakeWheelBoard` | one board on the CAN bus: heartbeat reply, motors and their timeout, sensor and limit frames | `rover_fakes/wheels/wheel_board.py` |
| `fake_wheels` | the boards, `can_bus` and the board nodes, as ROS topics only | `rover_fakes/wheels/fake_wheels_node.py` |

`ros2 launch rover_fakes bench.launch.py` runs the real rover's drive stack on `fake_wheels`. The CAN tests
put `FakeWheelBoard` on `vcan0` through `src/tests/support/fakes/firmware_boards.py`.

## Mock drive adapter

`mock_adapter` takes `mobility/effort_cmd` and publishes `mobility/wheel_feedback` and
`mobility/joint_states`, the names of the real adapter. Each joint is a DC motor driving an inertia with
friction. It shows that the pipeline works; it is not the rover's physics.

```bash
rover build
ros2 launch rover_fakes mock.launch.py input:=keyboard
ros2 launch rover_fakes fakes.launch.py node:=fake_wheels   # one fake alone: mock_adapter or fake_wheels
```

The launch starts the drive stack of `rover_bringup` `mobility.launch.py` with the same arguments. The e-stop
starts released, so the rover moves on the first command.

| Task | File |
|---|---|
| the motor simulation node | `rover_fakes/mock/mock_adapter_node.py` |
| its settings: noise, encoder counts, shaping | `config/mock.yaml` |
| the launch | `launch/mock.launch.py` |

Topics are in [`contract.yaml`](contract.yaml). Tests: `src/tests/ros2/support/rover_fakes`.
