# rover_health

Reports the health of the battery, the power box and the computers: readers publish readings, managers judge them
against limits and publish a verdict, and a summary joins the verdicts. The verdicts are only reported, nothing acts on
them. The states and their rules are in [HEALTH.md](docs/HEALTH.md). The ESP32 sketch of the power box is in
[firmware/esp32/power_box](../../../firmware/esp32/power_box/README.md).

## Nodes

| Node | Runs on | Reads | Publishes |
|---|---|---|---|
| `power_box_bridge` | the Pi | UDP packets of the power box ESP32, [described here](../../../docs/hardware/power_box_packet.md) | `health/battery` ([BatteryReadings](../../interfaces/rover_msgs/msg/BatteryReadings.msg)), `health/power_box` ([PowerBoxReadings](../../interfaces/rover_msgs/msg/PowerBoxReadings.msg)) |
| `computer_monitor_<computer>` | each computer to watch, named after it: `computer_monitor_pi`, `computer_monitor_jetson`, `computer_monitor_nuc` | `/sys`, `/proc`, `vcgencmd` where there is one | `health/computers/<computer>` ([ComputerReadings](../../interfaces/rover_msgs/msg/ComputerReadings.msg)), and a log line every `log_period` |
| `power_health` | the Pi, once | `health/battery`, `health/power_box` | `health/power` (DiagnosticArray) |
| `computer_health` | the Pi, once | `health/computers/<name>` of each watched computer | `health/computers` (DiagnosticArray) |
| `health_summary` | the Pi, once | `health/power`, `health/computers`, `mobility/health`, `can/can0/health`, `can/can1/health` | `health/summary` (DiagnosticArray) |

The monitor is the only node that runs on several computers, so only it gets the computer in its name: three nodes
of one name on one ROS domain would collide, and `rover status` could not tell them apart. The other four exist once
for the rover and keep their names. The executable and the `nodes` argument stay `computer_monitor`
(`computer_monitor_jetson` is accepted too); the node name is `computer_monitor_<computer>` from the `computer`
argument. Its topic carries the computer as well, so `computer_health` finds it whatever the node is called. Its
parameter files use the `/**` key, which reaches the node under any of these names.

Topic names are relative and listed in [contract.yaml](contract.yaml); [config/names.yaml](config/names.yaml) holds
the exact name behind each placeholder.

## Run

```
ros2 launch rover_health health.launch.py
ros2 launch rover_health health.launch.py nodes:=power_box_bridge
ros2 launch rover_health health.launch.py nodes:=computer_monitor computer:=jetson
ros2 launch rover_bringup health.launch.py
```

`rover_bringup health.launch.py` only includes the launch file of this package, with the same arguments.

To try the bridge with no power box, in a second terminal:

```
ros2 run rover_fakes fake_power_box --ros-args --params-file <rover_fakes share>/config/fake_power_box.yaml
```

## Settings

Every value is in `configs/health/` ([README](../../../configs/README.md#health)), with its unit and source. A node
started without its files stops and names the missing parameter.

| Setting | File | Value |
|---|---|---|
| `udp_port` | `power_box.yaml` | 4210, a placeholder until the sketch exists |
| `zero_volts`, `sensitivity` | `power_box.yaml` | 2.5 V, 0.033 V/A: the current is `abs(volts - zero_volts) / sensitivity` |
| `computer`, `cpu_patterns` | `computers.yaml` | which sensor is the CPU on the pi, the jetson and the nuc (jetson and nuc are placeholders) |

## How it is built

| File | Job |
|---|---|
| `power_box/packet.py` | `PacketDecoder`: checks and decodes one line of text |
| `power_box/link_stats.py` | `LinkStats`: packet rate, loss from sequence gaps, restarts, age |
| `power_box/current_sensor.py` | `CurrentSensor`: sensor volts to amps |
| `power_box/mapping.py` | `PacketMapper`: a packet to the values of the two readings |
| `power_box/power_box_bridge_node.py` | the node: a UDP socket, the decoder and two publishers |
| `computer/probes.py` | `ComputerProbes`: temperatures, throttle flags, load, memory, disk and supply voltages |
| `computer/log_line.py` | `LogLine`: the text of the log line |
| `computer/computer_monitor_node.py` | the node: a timer, the probes and one publisher |
| `rules/` | `LimitBand` and `BandJudge`, `PowerRules`, `ComputerRules`, `SummaryRules`: the verdicts, plain Python |
| `managers/` | the three manager nodes, `HealthDiagnostics` (rows to a DiagnosticArray) and `MessageFacts` |
| `settings.py` | `PackageFiles` and `SensorQos` |

The logic is plain Python and is tested without ROS in `src/tests/unit/hardware/rover_health`. The nodes are tested
in `src/tests/ros2/hardware/rover_health`.

## Limits

- The current has no sign: the sensor gives only the size of the current.
- `vcgencmd` exists only on a Raspberry Pi. On the Jetson and the NUC the flags are false and the voltages are empty.
- The Jetson and NUC CPU sensor patterns are guesses until someone lists the sensor names on those machines.
- Every limit in `configs/health/limits.yaml` is a placeholder until the bench test.
- Nothing here has run on the rover. The power box packet has never come from a real ESP32.
