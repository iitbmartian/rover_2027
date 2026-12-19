# power_box

The ESP32 of the power box, in one file: [power_box.ino](power_box.ino). It measures the battery voltage and a
current sensor, reads a DHT11, listens to the Daly BMS over Bluetooth, sounds two buzzers when the battery is low, and
serves one text line a second over Wi-Fi on a WebSocket. The Pi side is `power_box_bridge` in
[rover_health](../../../src/hardware/rover_health/README.md).

**Status: compiles, not flashed.** With NimBLE-Arduino 2.6.0, WebSockets 2.7.2 and DHT sensor library 1.4.7 it builds into
1,186,972 bytes on core 3.3.13 (the core of CI), which is 90% of the default 1,310,720-byte partition, with 17% of
the RAM used by globals. Core 4.0.0 was not rebuilt after the WebSocket change. Nothing has run on the board, on the BMS or on the rover. See [what is untested](#untested).

## Board and libraries

| Item | Value |
|---|---|
| Board | DOIT ESP32 DEVKIT V1 (classic ESP32), FQBN `esp32:esp32:esp32doit-devkit-v1` |
| Core | Arduino-ESP32 (`esp32:esp32`) 3.3.13 as CI pins it. Core 4.0.0 built before the WebSocket change |
| Partition | the default one. No Partition Scheme change is needed |
| DHT library | `DHT sensor library` and `Adafruit Unified Sensor`, both by Adafruit, from the Library Manager |
| BLE library | `NimBLE-Arduino` by h2zero, version 2.x, from the Library Manager |
| WebSocket library | `WebSockets` by Markus Sattler (links2004), from the Library Manager |

**Why NimBLE.** The BLE library of the core, with Wi-Fi, is too big for the default 1.2 MB app partition, and the
DOIT board has no Partition Scheme menu. Core 4.0.0 no longer ships `BLEDevice.h` at all. NimBLE is a much smaller
Bluetooth stack with the same job. If the build is still too big, turn off the Core Debug Level (Tools menu).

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

## The BMS over Bluetooth

The Daly Smart BMS (6S) has a Bluetooth module named `DL-xxxxxxxx`. The ESP32 is its client.

| Item | Value |
|---|---|
| Service | `0xFFF0` |
| Notify (BMS to ESP32) | `0xFFF1` |
| Write (ESP32 to BMS) | `0xFFF2` |
| Connections | **one at a time**: close the DALY phone app, or switch the phone's Bluetooth off, while the ESP32 runs |
| Request | `A5 40 <cmd> 08 00 00 00 00 00 00 00 00 <checksum>` |
| Reply | `A5 01 <cmd> 08 <8 data bytes> <checksum>` |
| Checksum | the low byte of the sum of the first 12 bytes. Example, command 0x90: `A5 40 90 08 00 00 00 00 00 00 00 00 7D` |

The UUIDs are the common ones and have to be checked on the real module with a BLE scanner. The sketch asks for five
commands every 2 s, 200 ms apart:

| Command | Data | Goes into the packet as |
|---|---|---|
| 0x90 | pack voltage 0.1 V; current (raw - 30000) x 0.1 A; charge 0.1 % | `pack_voltage`, `pack_current` (sign flipped, so discharge is positive), `soc` |
| 0x92 | hottest and coldest sensor, raw - 40 degC | `bms_temperature_max`, `bms_temperature_min` |
| 0x93 | charge and discharge MOSFET; remaining capacity in mAh | `charge_mos`, `discharge_mos`, `remaining_capacity` |
| 0x94 | cycle count | `cycles` |
| 0x95 | cell voltages in mV, three a frame, two frames | `cell_voltage_1` to `cell_voltage_6` |

Notifications may arrive in pieces or joined, so the bytes go through a stream buffer: find `A5 01`, take 13 bytes,
check the sum, otherwise drop one byte and look again. Scanning and connecting block for seconds, so they run in their
own FreeRTOS task. The main loop never calls `delay()`.

## The buzzers

| Situation | Buzzers |
|---|---|
| the BMS pack voltage and the battery pin are both under 21 V | 0.5 s on, 0.5 s off (1 Hz), `buzzer_alarm` 1 |
| the BMS is silent for 10 s or never heard, and the battery pin is under 21 V | 0.2 s on, 1.8 s off, `buzzer_alarm` 2 |
| anything else | off, `buzzer_alarm` 0 |

An alarm starts after the voltage has been low for 3 s and ends only above 21.5 V. The decision does not use Wi-Fi, so
it works with Wi-Fi off. The slower pattern, the debounce, the hysteresis and the 10 s are placeholders to confirm.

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
| BLE with the real Daly BMS | the UUIDs, the module's name and the one-connection rule are unconfirmed |
| Wi-Fi and BLE together on one radio | they share it. Throughput and drops are unmeasured |
| DHT11 read time against Wi-Fi and BLE | the read disables interrupts for a few ms |
| the ADC factors and the 2.5 V, 0.033 V/A of the current sensor | the owner's numbers, not checked on the bench |
| the buzzers with Wi-Fi off | active or passive buzzer type unknown. The drive is a plain HIGH and LOW |
| the WebSocket server on the board: clients, drops, a stalled client, flash and heap with BLE and Wi-Fi | not run on a board. `BOX_GATEWAY` is an assumption, the alarm timing a placeholder |
| the checks of this folder | `power_box` is listed in `firmware/esp32/imported.txt`, so no board rule, linter or CI build covers it. It has no PC tests |
