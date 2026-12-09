# Debugging CAN

Commands and checks for [rover_can](../../src/hardware/can_bus/rover_can/README.md). Back to the
[CAN overview](README.md).

`can-utils` provides `candump`, `cansend` and `canbusload`. Interfaces are `can0` (drive) and `can1` (payload), set in
`configs/can/buses.yaml`; the names below are those of `config/can_topics.yaml`.

The first steps for "no data is coming" are in the [package README](../../src/hardware/can_bus/rover_can/README.md#no-data-is-coming).
Heartbeat request and reply of a board are types 2 and 6 ([ids](frames.md#id-layout)).

Control and reset of the manager: `ros2 service call /can/control rover_msgs/srv/CanControl ...` (`/can/can1/control`
on `can1`) and `ros2 service call /can/health/reset std_srvs/srv/Trigger`. Use `rover can` rather than the
driver's own service ([manager](manager.md#control)).

To test a board by hand, stop the stack first, so nothing else sends: `cansend can0 029#0000000001` sends a motors
frame to `fr` (a board may move). Send on `vcan0` unless a person stands clear of the rover.

## See CAN data

| Where | Command |
|---|---|
| real bus | `candump -td -ta can0` (add `-L` for a log file line format), `canbusload can0@500000` |
| virtual bus | `sudo modprobe vcan`, `sudo ip link add dev vcan0 type vcan`, `sudo ip link set up vcan0`, then `candump vcan0` |
| fake boards | `FakeWheelBoard` of `rover_fakes` answers on `vcan0` ([rover_fakes](../../src/tests/support/rover_fakes/README.md)); start `can.launch.py channel:=vcan0 composed:=false` |

A decoded live view is planned as `rover can monitor` (issue #63).

## Decode a frame

Use the loader and the class file of the board:

```python
from rover_configs import ConfigLoader

config = ConfigLoader().load()
config.can_id("fl", "sensors")                    # 0x044
config.frame("fl", "sensors").decode(bytes.fromhex("0A00 F6FF 0000 0000"))
```

By hand: [the byte layout](frames.md#id-layout). The topic `can/<device>/rx` carries the raw `CanFrame`, so `ros2 topic echo /can/fl/rx` shows the same bytes.

## Symptoms

| Symptom | Likely cause | Check | Fix |
|---|---|---|---|
| no frames at all | interface down, wrong bit rate, no termination, boards unpowered | `ip -details link show can0`, `candump can0` | run `setup_can.sh`; fix wiring and power |
| the Pi sends, no board answers | board off, wrong node id or bus, crystal or bit rate of the board differs | `candump -td -ta can0`: only request ids seen | compare `configs/can/nodes.yaml` with the firmware; set the same bit rate |
| a board restarts every second | the board resets on its own: power dip, or a watchdog fed too late | the heartbeat reply's `last_sequence` and `overflows`, supply voltage | fix the supply; check the firmware loop |
| wrong values | a frame layout differs between firmware and `configs/can/classes/`, or `id_shift` differs | decode by hand as above; `config_hash` in `heartbeat_reply` against the launch file's hash | change both sides together, see [adding or changing a message](frames.md#adding-or-changing-a-message) |
| one bus works, the other does not | the second MCP2515 is not set up in `config.txt`, or `setup_can.sh` did not bring up `can1`, or the board sits on the other bus | `ip -details link show can1`, `bus:` of the board in `nodes.yaml` | add its overlay (see [setup](setup.md#configtxt)); set `bus:` |
| two boards collide | the same `node_id` on one bus: the link base firmware uses 9, the wrist's id, while `nodes.yaml` has 8 | `candump` shows frames of one id from two sources | reflash one board; ids are unique per bus |
| bit rate mismatch | `bitrate` differs from the board's | error counters of `ip -s link show` rise, state goes to `BUS-OFF` | set both to the value of `buses.yaml` |
| silent bus after an e-stop | the driver is deactivated, or a board is stopped | `rover can status`, `ros2 lifecycle get /can_bus` | `rover can start`; boards: `rover can restart <boards>` |
| a board gets no duty after it restarted | `wheel_actuator` holds duty until the heartbeat reply is right again | `rover can status fr`: `unhealthy` or `lost`; `refused` of `wheel_actuator` in `diagnostics` | check the heartbeat steps above; the duty follows by itself |
