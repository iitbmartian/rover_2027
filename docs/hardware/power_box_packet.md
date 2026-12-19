# Power box packet

What the ESP32 of the power box serves over Wi-Fi, field by field. The sender is the sketch in
`firmware/esp32/power_box/` (written, not yet flashed). The reader is `power_box_bridge` of
[rover_health](../../src/hardware/rover_health/README.md). The layout lives in
[power_box.yaml](../../configs/health/power_box.yaml); this page explains it. Change one, change both.

## Transport

| Item | Value | Source |
|---|---|---|
| Protocol | WebSocket, one text message per packet. The ESP32 is the server, the Pi connects | issue on the WebSocket link |
| Address | `ws://192.168.69.121/power_box`, port 80. The address is fixed in the sketch (`BOX_ADDRESS`) and reserved in the router | `url` in `power_box.yaml` |
| Rate | one packet a second | owner's choice |
| Direction | ESP32 to the clients. The box takes no commands: what a client sends is dropped | |
| Clients | up to 3 at once (the Pi and two more). A client that stops answering pings is dropped | `LINK_CLIENTS_MAX` in the sketch |
| Size | about 160 bytes | `maximum_length` is 300 |

Read it without ROS: `websocat ws://192.168.69.121/power_box` prints the lines, and a browser at
`http://192.168.69.121/` shows the latest one.

A line sent while no client is connected is not kept: the next one comes a second later, and the bridge counts the
gap in the sequence as loss (`link_loss`) once it is connected again. The bridge connects again by itself after a
drop, waiting 1 s, then 2 s, up to 15 s (`reconnect_*` in `power_box.yaml`). A box that stays silent is judged by
the timeouts of the verdict, as before.

## The line

```
PB1,<field>,<field>,...,<field>*<checksum>
```

- `PB` and `1` are the prefix and the version. A line of another version is refused with its version in the log.
- Fields are numbers written as text and separated by commas. There are 24, in the order below.
- A value the ESP32 does not have is written `nan`. A whole-number field is never `nan`: it uses `-1` where it is
  not known.
- `*` is followed by two hex digits: the XOR of every byte before the `*`. A line whose checksum does not agree is
  refused. Upper or lower case digits are both read.
- A line may end with `\n` or `\r\n`.

Example (the numbers of the fake power box in `rover_fakes`):

```
PB1,0,3600,-61,0,0.4,2.512,24.6,27.0,55.0,24.7,3.2,87.5,17.5,12,1,1,31.0,29.0,4.11,4.12,4.1,4.11,4.12,4.11*15
```

## Fields

| # | Name | Kind | Unit on the wire | Becomes | Source on the ESP32 |
|--:|---|---|---|---|---|
| 1 | `sequence` | int | count, 0 after a restart | `PowerBoxReadings.sequence` | counter |
| 2 | `uptime` | int | s | `PowerBoxReadings.uptime` | `millis()` |
| 3 | `wifi_rssi` | int | dBm | `PowerBoxReadings.wifi_rssi` | Wi-Fi library |
| 4 | `buzzer_alarm` | int | 0 off, 1 under voltage, 2 BMS silent | `PowerBoxReadings.buzzer_alarm` | the alarm state |
| 5 | `bms_age` | float | s since the BMS last answered, -1 never | `BatteryReadings.bms_age` | BLE timestamps |
| 6 | `current_sensor_volts` | float | V, after the 2.5/1.65 factor | rail `current_sensor`, and the current | GPIO34 (J2_5), ADC |
| 7 | `battery_volts` | float | V, after the factor 11 | rail `battery` | GPIO35 (J2_6), ADC |
| 8 | `box_temperature` | float | degC | `PowerBoxReadings.temperature` | DHT11, GPIO4 (J3_13) |
| 9 | `box_humidity` | float | %RH | `PowerBoxReadings.humidity` | DHT11 |
| 10 | `pack_voltage` | float | V | `BatteryReadings.voltage` | BMS, command 0x90 |
| 11 | `pack_current` | float | A, positive while discharging | `BatteryReadings.current` | BMS, command 0x90 |
| 12 | `soc` | float | percent | `BatteryReadings.soc`, times 0.01 | BMS, command 0x90 |
| 13 | `remaining_capacity` | float | Ah | `BatteryReadings.remaining_capacity` | BMS, command 0x93 |
| 14 | `cycles` | int | count, -1 not known | `BatteryReadings.cycles` | BMS, command 0x94 |
| 15 | `charge_mos` | int | 1 on, 0 off, -1 not known | `BatteryReadings.charge_mos` | BMS, command 0x93 |
| 16 | `discharge_mos` | int | 1 on, 0 off, -1 not known | `BatteryReadings.discharge_mos` | BMS, command 0x93 |
| 17 | `bms_temperature_max` | float | degC | `cell_temperatures[0]` | BMS, command 0x92 |
| 18 | `bms_temperature_min` | float | degC | `cell_temperatures[1]` | BMS, command 0x92 |
| 19 to 24 | `cell_voltage_1` to `cell_voltage_6` | float | V | `cell_voltages` | BMS, command 0x95 |

The BMS commands are those of the Daly brief of the owner (service 0xFFF0, notify 0xFFF1, write 0xFFF2). The
Daly frame reports the current negative while discharging; the ESP32 flips the sign, so every reader sees the
discharge as positive.

## The current

The sensor gives a voltage, and the bridge turns it into a current:

```
current = abs(current_sensor_volts - zero_volts) / sensitivity
```

`zero_volts` is 2.5 V and `sensitivity` is 0.033 V/A, both in `power_box.yaml`. The absolute value means that only
the size of the current is known, not its direction. The 0.033 V/A is the owner's number and is not yet checked
against the sensor's datasheet.

## What the bridge does with a bad line

| Fault | What happens |
|---|---|
| over 300 bytes, not text, no or wrong checksum | refused, counted, logged at most every 10 s |
| other prefix or version | refused, the log names the version |
| not 24 fields | refused, the log gives both counts |
| a field that is not a number, or infinite | refused, the log names the field |
| `nan` in a whole-number field | refused, the log names the field |
| `buzzer_alarm` outside 0, 1, 2 | refused |
| `charge_mos` or `discharge_mos` outside -1 to 1, `cycles` outside -1 to 2^31-1, `sequence` or `uptime` outside 0 to 2^32-1 | refused, the log names the field |

Nothing is published for a refused line. The earlier readings stay the latest ones, and `link_loss` shows the gap.

## Not yet known

- The gateway of the box (`BOX_GATEWAY`, assumed 192.168.69.1) and the /24 netmask: to confirm with the network plan.
- The sketch's address bands and `rover connect --list`: not done, they belong to the device profiles (#177).
- Whether the current sensor really outputs 2.5 V at zero current and 0.033 V/A: the owner's numbers, to confirm
  on the bench.
- How the DHT11 and the Wi-Fi radio behave together on the real board: untested.
