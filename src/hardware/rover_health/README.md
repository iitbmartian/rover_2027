# rover_health

Reports the health of the battery, the power box and the computers: readers publish readings, managers judge them
against limits and publish a verdict for each domain, power and computers. The verdicts are only reported, nothing acts
on them. The states and their rules are in [HEALTH.md](docs/HEALTH.md). The ESP32 sketch of the power box is in
[firmware/esp32/power_box](../../../firmware/esp32/power_box/power_box.ino).

## Nodes

| Node | Runs on | Reads | Publishes |
|---|---|---|---|
| `power_box_bridge` | the Pi | the lines of the power box ESP32, which it reads as a WebSocket client, [described here](../../../docs/hardware/power_box_packet.md) | `health/battery` ([BatteryReadings](../../interfaces/rover_msgs/msg/BatteryReadings.msg)), `health/power_box` ([PowerBoxReadings](../../interfaces/rover_msgs/msg/PowerBoxReadings.msg)) |
| `computer_monitor` | every computer, the Pi and each other computer to watch | `/sys`, `/proc`, `vcgencmd` where there is one | `health/computers/<computer>` ([ComputerReadings](../../interfaces/rover_msgs/msg/ComputerReadings.msg)), and a log line every `log_period` |
| `power_health` | the Pi | `health/battery`, `health/power_box` | `health/power` (DiagnosticArray) |
| `computer_health` | the Pi | `health/computers/<name>` of each watched computer | `health/computers` (DiagnosticArray) |

The Pi runs all four nodes. Every other computer (the Jetson, the NUC) runs only its `computer_monitor`, and the
verdicts on the Pi read its readings from `health/computers/<name>` over the shared ROS domain. The launch file
enforces this: on another computer it starts the monitor alone, and refuses any other node. The monitor is named after
its computer (`computer_monitor_pi`, `computer_monitor_jetson`, `computer_monitor_nuc`), as three nodes of one name on
one domain would collide.

Topic names are relative and listed in [contract.yaml](contract.yaml); [config/names.yaml](config/names.yaml) holds
the exact name behind each placeholder.

## Run

```
ros2 launch rover_health health.launch.py                              # on the Pi: all four nodes
ros2 launch rover_health health.launch.py nodes:=power_box_bridge      # on the Pi: some of them
ros2 launch rover_health health.launch.py computer:=jetson             # on the Jetson: its monitor only
ros2 launch rover_health health.launch.py computer:=nuc                # on the NUC: its monitor only
ros2 launch rover_bringup health.launch.py                             # the same, through rover_bringup
```

`rover_bringup health.launch.py` only includes the launch file of this package, with the same arguments.

To try the bridge with no power box, in a second terminal:

```
ros2 run rover_fakes fake_power_box --ros-args --params-file <rover_fakes share>/config/fake_power_box.yaml
```

The fake is a WebSocket server on 127.0.0.1:8081. Start the bridge with `params:=<that file>` (the file also
holds the `url` of the bridge) so that it connects there.

## Settings

Every value is in `configs/health/` ([README](../../../configs/README.md#health)), with its unit and source. A node
started without its files stops and names the missing parameter.

| Setting | File | Value |
|---|---|---|
| `url`, `reconnect_first`, `reconnect_max`, `reconnect_factor`, `ping_interval`, `ping_timeout` | `power_box.yaml` | `ws://192.168.69.121/power_box`, the fixed address of the sketch; retry after 1 s, doubling up to 15 s; a ping every 5 s |
| `zero_volts`, `sensitivity` | `power_box.yaml` | 2.5 V, 0.033 V/A: the current is `abs(volts - zero_volts) / sensitivity` |
| `computer`, `cpu_patterns` | `computers.yaml` | which sensor is the CPU on the pi, the jetson and the nuc (jetson and nuc are placeholders) |

## How it is built

| File | Job |
|---|---|
| `power_box/packet.py` | `PacketDecoder`: checks and decodes one line of text |
| `power_box/link_stats.py` | `LinkStats`: packet rate, loss from sequence gaps, restarts, age |
| `power_box/current_sensor.py` | `CurrentSensor`: sensor volts to amps |
| `power_box/mapping.py` | `PacketMapper`: a packet to the values of the two readings |
| `power_box/power_box_bridge_node.py` | the node: the link, the decoder and two publishers |
| `power_box/box_link.py` | `BoxLink`: the WebSocket client in its own thread, reconnecting with a back-off (`Backoff`) |
| `computer/probes.py` | `ComputerProbes`: temperatures, throttle flags, load, memory, disk and supply voltages |
| `computer/log_line.py` | `LogLine`: the text of the log line |
| `computer/computer_monitor_node.py` | the node: a timer, the probes and one publisher |
| `rules/` | `LimitBand` and `BandJudge`, `PowerRules`, `ComputerRules`: the verdicts, plain Python |
| `managers/` | the two manager nodes, `HealthDiagnostics` (rows to a DiagnosticArray) and `MessageFacts` |
| `settings.py` | `PackageFiles` and `SensorQos` |

The logic is plain Python and is tested without ROS in `src/tests/unit/hardware/rover_health`. The nodes are tested
in `src/tests/ros2/hardware/rover_health`.

## Limits

- The current has no sign: the sensor gives only the size of the current.
- `vcgencmd` exists only on a Raspberry Pi. On the Jetson and the NUC the flags are false and the voltages are empty.
- The Jetson and NUC CPU sensor patterns are guesses until someone lists the sensor names on those machines.
- Every limit in `configs/health/limits.yaml` is a placeholder until the bench test.
- Nothing here has run on the rover. The power box packet has never come from a real ESP32.
