# rover_bench

The Bench of the real rover: the action server with which a person runs any board by hand, raw, for a time. It sends each
run to the command mux of the board in [rover_can_boards](../can/rover_can_boards/README.md), which lets it win over
the controls. Simulators start no Bench: they take `hw/<board>/command` directly.

```bash
ros2 launch rover_bench bench.launch.py          # the node bench; rover_bringup hardware.launch.py includes it
ros2 action send_goal --feedback bench/run rover_msgs/action/BenchRun \
  "{board: fr, motor1_duty: 0.2, motor2_duty: .nan, input_velocity: .nan, seconds: 1.0}"
rover bench fr 0.2 0 1                      # the same: duties of motor1 and motor2, seconds; Ctrl+C stops it
ros2 service call bench/stop_all std_srvs/srv/Trigger
```

## How it works

- `bench` serves `bench/run` (`rover_msgs/BenchRun`). A goal names a board, the raw values (`motor1_duty`,
  `motor2_duty` of an STM32 board, `servo` of the gripper, `input_velocity` of an ODrive axis; NaN or, for the servo,
  below 0: not sent; a 0 for a box the board does not have counts as not given, any other value for it is refused)
  and the seconds.
- **No limit on duty or time.** A person runs a board at any duty and for any time. Only what cannot be carried out is
  refused, as `refused` with the reason: a duty outside -1 to 1, a servo outside 0 to 1, a speed that does not fit the
  float32 of the frame, a value the board has no motor for, seconds that are not a number above 0, all zeros, an unknown
  board, a board whose mux does not listen (only the node `<board>_command_mux` counts, not `ros2 topic echo`), an
  engaged brake.
- **What stops a run:** the time given, a cancel of the action (Ctrl+C of `rover bench`), the service `bench/stop_all`,
  the brake, a newer run of the same board, a mux that stops listening or whose `hw/<board>/command_source` has not
  said `bench` for longer than `bench_hold` (so a mux or board node that restarts does not bring an old run back),
  and then the zeros. When the terminal is lost without a cancel, the run
  goes on until its time is up. The wrist, gripper, shoulder and elbow have no limit switch the Bench could rely on.
- The brake is above the Bench: engaging it ends every run, and releasing it starts none again.
- Every `tick_period` (0.02 s) the bench sends the run on `hw/<board>/bench_command`, as typed: no sign or scale.
  When the time is up, or on a cancel or `bench/stop_all`, it sends `zero_frames` zeros, then nothing, and the mux hands
  the board back to the controls. The zeros leave a servo out, so it holds. An ODrive axis that is not in closed
  loop gets a command that sets nothing between its start requests, so the mux's hold never lapses.
- Each board gets the message of its class: `Stm32BoardCommand` (wheels, wrist, link base), `Stm32ServoBoardCommand`
  (gripper) or `OdriveBoardCommand` (shoulder, elbow).
- An ODrive axis is first asked into closed loop at zero speed, with the numbers of `configs/arm/boards.yaml`.
  Its `hw/<board>/state` says when it is there. After a run it stays there.
- The feedback gives the seconds left and who drives the board, from the mux's `hw/<board>/command_source`.
- Names, forms and boxes come from `configs/bench/boards.yaml`, through the parameter file of `rover_configs`
  (`bench_parameters.py`). `rover bench` reads the same file.

## Live parameters

Every value is a parameter of the node `bench` and can change while it runs. A new value is checked first; a wrong one is
refused with the reason. `BenchParameterTable` lists the kind and check of each.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `tick_period` (0.005 to 0.05 s), `zero_frames`, `restart_delay`, `odrive.*` | applies at once |
| Restart | `run_action`, `stop_all_service`, every topic, `command_depth`, `boards`, `<board>.message`, `<board>.boxes` | every run ends with its zeros, then the action, service and topics are rebuilt; a goal meanwhile is refused with `the bench is restarting` |

A rebuild that fails is logged and the old boards keep working. Values set live last until the node stops; the file
keeps them.

```bash
ros2 param set /bench zero_frames 10        # at once
ros2 param set /bench run_action bench/go   # ends every run, then rebuilds
```

## Where things are

| Looking for | File |
|---|---|
| the node: action, service, ticks, rebuild | `src/bench/bench_node.cpp` |
| its parameters, and the kind and check of each | `include/rover_bench/bench/`, `src/bench/bench_parameters.cpp`, `src/bench/bench_parameter_table_logic.cpp` |
| runs, zeros after a run, no ROS | `include/rover_bench/runs/run_schedule.hpp`, `src/runs/run_schedule_logic.cpp` |
| the boxes of a board, no ROS | `include/rover_bench/forms/board_form.hpp`, `src/forms/board_form_logic.cpp` |
| values into a command message, ODrive start | `include/rover_bench/commands/command_maker.hpp` |
| launch | `launch/bench.launch.py` |
| topics, service, action | `contract.yaml` |

## Tests

| Suite | Checks |
|---|---|
| `src/tests/unit/hardware/rover_bench/` | `RunSchedule`, `BoardForm`, `CommandMaker`, `BenchParameterTable` (gtest) |
| `src/tests/ros2/hardware/rover_bench/test_bench_node.py` | the action: commands, zeros, quiet; cancel; stop all; refused for a value that cannot be sent, for an unknown board, for a board without a mux (a node that only listens is none) and with the brake engaged; a goal left at its defaults runs; the brake ends a run; a run ends when its mux stops listening or stops saying bench; a new name rebuilds the node, a failed rebuild keeps the old boards |
| `src/tests/ros2/hardware/rover_bench/test_launch.py` | the bench starts and matches `contract.yaml` |
