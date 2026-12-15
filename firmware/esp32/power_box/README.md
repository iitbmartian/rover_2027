# power_box

The ESP32 of the power box. It measures the battery voltage and a current sensor, reads a DHT11, listens to the
Daly BMS over Bluetooth, sounds two buzzers when the battery is low, and sends one text line a second to the Pi over
Wi-Fi. The Pi side is `power_box_bridge` in [rover_health](../../../src/hardware/rover_health/README.md).

**Status: written, not flashed.** Nothing here has run on the board, on the BMS or on the rover. See
[what is untested](#untested).

## Board and tools

| Item | Value |
|---|---|
| Board | DOIT ESP32 DEVKIT V1 (classic ESP32) |
| Core | Arduino-ESP32 core 3.x (`esp32:esp32`) |
| FQBN | `esp32:esp32:esp32doit-devkit-v1` |
| Libraries | `DHT sensor library` and `Adafruit Unified Sensor`, both by Adafruit, from the Library Manager. BLE and Wi-Fi are in the core |
| Partition | Huge APP (3 MB, no over-the-air update): Wi-Fi and the built-in BLE library do not fit the default 1.2 MB |

In the Arduino IDE the DOIT board has no Partition Scheme menu. Pick the board **ESP32 Dev Module** (the same chip)
and set Tools, Partition Scheme to "Huge APP (3MB No OTA/1MB SPIFFS)". The command line build in `board.yaml`
sets the same partition with build properties. Whether that works for this board is checked by the first CI run.

## Wiring

| Pin | Connector | Job | Config name |
|---|---|---|---|
| GPIO34 | J2_5 | current sensor voltage, ADC1, input only | `PIN_CURRENT_SENSOR` |
| GPIO35 | J2_6 | battery voltage through a divider of 11, ADC1, input only | `PIN_BATTERY_VOLTS` |
| GPIO4 | J3_13 | DHT11 data | `PIN_DHT` |
| GPIO25 | | buzzer A | `PIN_BUZZER_A` |
| GPIO26 | | buzzer B | `PIN_BUZZER_B` |

Both ADC pins are on ADC1, which Wi-Fi does not disturb (ADC2 would be). Each pin is read with
`analogSetPinAttenuation(pin, ADC_11db)` and `analogReadMilliVolts`. The sensor volts are the pin volts times
2.5/1.65, the battery volts are the pin volts times 11. Both factors are in `config.h`.

## Wi-Fi and the Pi

The sketch joins the network named at the top of `power_box.ino` and sends one UDP datagram a second to the Pi at
`PI_ADDRESS`, port `UDP_PORT` (4210). The datagram is one text line of about 160 bytes. It is described field by
field in [power_box_packet.md](../../../docs/hardware/power_box_packet.md).

- UDP has no connection and no repeat. A packet sent while Wi-Fi is down is dropped; the next one carries a higher
  `sequence`, and the Pi counts the gap as loss.
- The Wi-Fi core reconnects by itself. When the link has stayed down for `WIFI_RETRY_MS` (30 s), the sketch starts a fresh join. It never cuts off a join that is under way. The loop never waits for Wi-Fi.
- **Wi-Fi name, password and the Pi address are placeholders (`CHANGE_ME`) at the top of `power_box.ino`.** Put the
  real ones in on your own computer and never commit them. This differs from the rule in
  [firmware:structure](../../../.claude/skills/firmware/skills/structure/SKILL.md) and the
  [ESP32 README](../README.md), which keep secrets in an ignored `secrets.h`; the owner chose constants at the top.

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

The UUIDs are the common ones and have to be checked on the real module with a BLE scanner. The sketch asks for
five commands every 2 seconds, 200 ms apart:

| Command | Data | Goes into the packet as |
|---|---|---|
| 0x90 | pack voltage 0.1 V; current (raw - 30000) x 0.1 A, negative while discharging; charge 0.1 % | `pack_voltage`, `pack_current` (sign flipped, so discharge is positive), `soc` |
| 0x92 | hottest and coldest sensor, raw - 40 degC | `bms_temperature_max`, `bms_temperature_min` |
| 0x93 | charge and discharge MOSFET; remaining capacity in mAh | `charge_mos`, `discharge_mos`, `remaining_capacity` |
| 0x94 | cycle count | `cycles` |
| 0x95 | cell voltages in mV, three a frame, two frames | `cell_voltage_1` to `cell_voltage_6` |

Notifications may arrive in pieces or joined, so the bytes go through a stream buffer: find `A5 01`, take 13 bytes,
check the checksum, otherwise drop one byte and look again. The BMS does not report a real state of health, so none
is sent.

BLE connects and scans in a task of its own, because both block. The main loop never does.

## The buzzers

| Situation | Buzzers |
|---|---|
| the BMS pack voltage and the battery pin are both under 21 V | 0.5 s on, 0.5 s off (1 Hz), `buzzer_alarm` 1 |
| the BMS answers but has not given its pack voltage yet, and the battery pin is under 21 V | 0.5 s on, 0.5 s off (1 Hz), `buzzer_alarm` 1 |
| the BMS is silent for `BMS_TIMEOUT_MS` or never heard, and the battery pin is under 21 V | slower pattern, 0.2 s on, 1.8 s off, `buzzer_alarm` 2 |
| anything else | off, `buzzer_alarm` 0 |

An alarm starts after the voltage has been low for `ALARM_DEBOUNCE_MS` and ends only above 21 V plus
`ALARM_HYSTERESIS_V`. The buzzer decision runs before and apart from Wi-Fi, so it works with Wi-Fi off. The
slower pattern, the debounce, the hysteresis and the timeout are placeholders to confirm.

## Files

| File | Job |
|---|---|
| `power_box.ino` | the shell: pins, Wi-Fi, the BLE task, UDP |
| `config.h` | every value, with its source; `board.yaml` and a test hold the same |
| `src/bms_frames.*` | `BmsFrames` reads replies, `BmsPoller` times the requests |
| `src/buzzer_logic.*` | `BuzzerLogic` |
| `src/packet_line.*` | `PacketLine` writes the line |
| `src/power_box_logic.*` | `PowerBox` joins them |
| `board.yaml` | the manifest of the board tests |

Tests are in `src/tests/ros2/firmware/power_box/`. They run the logic in `src/` on a PC and decode every packet with
the decoder of `rover_health`, built from `configs/health/power_box.yaml`.

## Build and flash

A person does this; the repository's checks do not flash.

1. Install the core: Boards Manager, "esp32 by Espressif Systems", version 3.x.
2. Install the two libraries from the Library Manager.
3. Edit the three placeholders at the top of `power_box.ino` (never commit them).
4. Choose the board and the Huge APP partition as above, and upload.
5. The sketch prints nothing to the Serial Monitor. Look at the Pi with
   `ros2 topic echo health/power_box`.

## Untested

| Thing | Why it is open |
|---|---|
| the sketch compiles | no compiler was available when it was written; CI runs `arduino-cli compile` |
| BLE with the real Daly BMS | the UUIDs, the module's name and the one-connection rule are unconfirmed |
| Wi-Fi and BLE together on one radio | they share it; throughput and drops are unmeasured |
| DHT11 read time against Wi-Fi and BLE | the read disables interrupts for a few ms |
| the ADC factors and the 2.5 V, 0.033 V/A of the current sensor | the owner's numbers, not checked on the bench |
| the buzzers with Wi-Fi off | active or passive buzzer type unknown; the drive is a plain HIGH and LOW |
| UDP port, Pi address, alarm timing | placeholders |
