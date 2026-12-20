# power_box

The ESP32 of the power box, in one file: [power_box.ino](power_box.ino). It measures the battery voltage and a
current sensor, reads a DHT11, sounds two buzzers when the battery is low, and
serves one text line a second over Wi-Fi on a WebSocket. The Pi side is `power_box_bridge` in
[rover_health](../../../src/hardware/rover_health/README.md).

**Status: compiles, not flashed.** CI builds it on core 3.3.13, and it takes about 70% of the default partition.
Nothing has run on the board or on the rover. See [what is untested](#untested).

## Board and libraries

| Item | Value |
|---|---|
| Board | DOIT ESP32 DEVKIT V1 (classic ESP32), FQBN `esp32:esp32:esp32doit-devkit-v1` |
| Core | Arduino-ESP32 (`esp32:esp32`) 3.3.13 as CI pins it. Core 4.0.0 built before the WebSocket change |
| Partition | the default one. No Partition Scheme change is needed |
| DHT library | `DHT sensor library` and `Adafruit Unified Sensor`, both by Adafruit, from the Library Manager |
| WebSocket library | `WebSockets` by Markus Sattler (links2004), from the Library Manager |

There is no Bluetooth: the box does not talk to the BMS.

## Wiring

| Pin | Connector | Job |
|---|---|---|
| GPIO34 | J2_5 | current sensor voltage, ADC1, input only |
| GPIO35 | J2_6 | battery voltage through a divider of 11, ADC1, input only |
| GPIO4 | J3_13 | DHT11 data |
| GPIO25, GPIO26 | | the two buzzers |

Both ADC pins are on ADC1, which Wi-Fi does not disturb (ADC2 would be). Each is read with
`analogSetPinAttenuation(pin, ADC_11db)` and `analogReadMilliVolts`. Sensor volts are the pin volts times 2.5/1.65,
because the PCB buffer scales 5 V down to 3.3 V. Battery volts are the pin volts times 11.

## Wi-Fi and the WebSocket

The box has a **fixed address**, `BOX_ADDRESS` 192.168.69.121 with `BOX_GATEWAY` and `BOX_NETMASK` (`WiFi.config`, no
DHCP). Reserve the same address in the router, and give the Pi's `url` in `configs/health/power_box.yaml` the same one.
The sketch holds no address of the Pi.

The box is a WebSocket **server** on port 80. The Pi's `power_box_bridge` connects as a client and reads one text
line a second, described field by field in [power_box_packet.md](../../../docs/hardware/power_box_packet.md).

| Way in | What it gives |
|---|---|
| `ws://192.168.69.121/power_box` | the lines. `websocat ws://192.168.69.121/power_box` shows them with no ROS |
| `http://192.168.69.121/` | a small page that opens the same link and prints the latest line |

- Read only: text that a client sends is ignored. Another path than `/power_box` is closed.
- Up to 3 clients at once (`LINK_CLIENTS_MAX`; the library has room for 5, and a fourth is closed). A client that misses 3 pings (every 5 s) is dropped.
- A line sent while no client is connected is dropped. The next carries a higher `sequence`, and the Pi counts the gap
  as loss. The buzzers never wait for a client: they decide on their own.
- The sketch joins again when Wi-Fi drops (`setAutoReconnect`), and begins afresh after 30 s down.
- **Wi-Fi name and password are constants at the top of `power_box.ino`.** The committed file holds `CHANGE_ME`. Put
  the real ones in on your own computer and never commit them. This differs from the [ESP32 README](../README.md),
  which keeps secrets in an ignored `secrets.h`. The owner chose constants at the top.
- The Pi and the ESP32 must be on the same network (the `192.168.69.x` one, or change the three addresses).

## The buzzers

| Situation | Buzzers |
|---|---|
| the battery pin is under 21 V | 0.1 s on, 0.1 s off (5 Hz), `buzzer_alarm` 1 |
| anything else | off, `buzzer_alarm` 0 |

An alarm starts after the voltage has been low for 3 s and ends only above 21.5 V. The decision uses only the battery
pin and does not use Wi-Fi, so it works with Wi-Fi off. The debounce and the hysteresis are placeholders to confirm.

## Build and flash

A person does this. The repository's checks do not flash.

1. Install the core: Boards Manager, "esp32 by Espressif Systems".
2. Install the libraries above from the Library Manager.
3. Edit the Wi-Fi name and password at the top of `power_box.ino`. Never commit them.
4. Choose the board DOIT ESP32 DEVKIT V1 and upload.
5. The sketch prints nothing to the Serial Monitor. Open `http://192.168.69.121/` in a browser on the same network, or
   look at the Pi with `ros2 topic echo health/power_box`.

From the command line: `arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 firmware/esp32/power_box`.

## Untested

| Thing | Why it is open |
|---|---|
| DHT11 read time against Wi-Fi | the read disables interrupts for a few ms |
| the ADC factors and the 2.5 V, 0.033 V/A of the current sensor | the owner's numbers, not checked on the bench |
| the buzzers with Wi-Fi off | active or passive buzzer type unknown. The drive is a plain HIGH and LOW |
| the WebSocket server on the board: clients, drops, a stalled client, flash and heap with Wi-Fi | not run on a board. `BOX_GATEWAY` is an assumption, the alarm timing a placeholder |
| the checks of this folder | `power_box` is listed in `firmware/esp32/imported.txt`, so no board rule, linter or CI build covers it. It has no PC tests |
