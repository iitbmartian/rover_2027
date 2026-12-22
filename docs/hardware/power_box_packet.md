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
PB2,<field>,<field>,...,<field>*<checksum>
```

- `PB` and `2` are the prefix and the version (version 2 has no BMS fields). A line of another version is refused with its version in the log.
- Fields are numbers written as text and separated by commas. There are 8, in the order below.
- A value the ESP32 does not have is written `nan`. A whole-number field is never `nan`: it uses `-1` where it is
  not known.
- `*` is followed by two hex digits: the XOR of every byte before the `*`. A line whose checksum does not agree is
  refused. Upper or lower case digits are both read.
- A line may end with `\n` or `\r\n`.

Example (the numbers of the fake power box in `rover_fakes`):

```
PB2,0,3600,-61,0,2.512,24.6,27.0,55.0*3E
```

## Fields

| # | Name | Kind | Unit on the wire | Published as | Source on the ESP32 |
|--:|---|---|---|---|---|
| 1 | `sequence` | int | count, 0 after a restart | not published, kept for the link statistics | counter |
| 2 | `uptime` | int | s | not published | `millis()` |
| 3 | `wifi_rssi` | int | dBm | not published | Wi-Fi library |
| 4 | `buzzer_alarm` | int | 0 off, 1 under voltage | not published | the alarm state |
| 5 | `current_sensor_volts` | float | V, after the 2.5/1.65 factor | `PowerBoxStatus.current`, through the sensor | GPIO34 (J2_5), ADC |
| 6 | `battery_volts` | float | V, after the factor 11 | `PowerBoxStatus.battery_voltage` | GPIO35 (J2_6), ADC |
| 7 | `box_temperature` | float | degC | `PowerBoxStatus.temperature` | DHT11, GPIO4 (J3_13) |
| 8 | `box_humidity` | float | %RH | `PowerBoxStatus.humidity` | DHT11 |

`health/power_box` carries the current, the battery voltage, the temperature and the humidity. The other fields are
sent and decoded, and `sequence` feeds the link statistics inside the bridge, but they are not put in the message.
The packet has no Bluetooth or BMS data: version 1 had it and is refused.

## The current

The sensor gives a voltage, and the bridge turns it into a current:

```
current = abs(current_sensor_volts - zero_volts) / sensitivity
```

`zero_volts` is 2.5 V and `sensitivity` is 0.033 V/A, both in `power_box.yaml`. The absolute value means that only
the size of the current is known, not its direction. The 0.033 V/A is the owner's number and is not yet checked
against the sensor's datasheet.

`current_sensor_volts` is first averaged over the last `current_average_count` packets (5), and `battery_volts` over
the last `battery_average_count` packets (5), both in `power_box.yaml`. The volts are averaged before the absolute
value, so noise around `zero_volts` averages to no current instead of a small positive one. A value that is not a
number is left out of the average.

## What the bridge does with a bad line

| Fault | What happens |
|---|---|
| over 300 bytes, not text, no or wrong checksum | refused, counted, logged at most every 10 s |
| other prefix or version | refused, the log names the version |
| not 8 fields | refused, the log gives both counts |
| a field that is not a number, or infinite | refused, the log names the field |
| `nan` in a whole-number field | refused, the log names the field |
| `buzzer_alarm` outside 0, 1 | refused |
| `sequence` or `uptime` outside 0 to 2^32-1 | refused, the log names the field |

Nothing is published for a refused line. The earlier reading stays the latest one, and the link statistics count the gap.

## Not yet known

- The gateway of the box (`BOX_GATEWAY`, assumed 192.168.69.1) and the /24 netmask: to confirm with the network plan.
- The sketch's address bands and `rover connect --list`: not done, they belong to the device profiles (#177).
- Whether the current sensor really outputs 2.5 V at zero current and 0.033 V/A: the owner's numbers, to confirm
  on the bench.
- How the DHT11 and the Wi-Fi radio behave together on the real board: untested.
