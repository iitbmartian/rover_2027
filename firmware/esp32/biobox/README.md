# BIOBOX board (ESP32-CAM)

Firmware for one BIOBOX: an AI-Thinker ESP32-CAM that sends time stamped camera frames at 1 Hz and switches a
**12 V LED (GPIO 12)** and a **12 V Peltier (GPIO 13)**, each through one channel of a 2-channel relay module.
It talks to the onboard computer (Raspberry Pi or NUC) over two TCP sockets on WiFi. There are up to four boxes,
each with its own static IP. The ROS driver is `biobox_driver` of [`rover_biobox`](../../../src/hardware/rover_biobox/README.md).
[docs/INTERFACE.md](docs/INTERFACE.md) is the contract between the two.

```
biobox/
├── biobox.ino             Arduino sketch: camera, WiFi, sockets, relay pins (chip calls only)
├── biobox_logic.hpp/.cpp    packets, command timeouts and the feed pace, plain C++ that runs on a PC
├── settings.h             every number: IP, ports, pins, timeouts, packet types
├── secrets.example.h      copy to secrets.h (git ignores it) and add the WiFi name and password
├── board.yaml             board manifest, compared with settings.h and configs/bio/biobox.yaml
├── tools/biobox_bench.py  frames and relay commands from a laptop, no ROS
└── docs/                  INTERFACE.md, biobox_diagrams.pdf (block and wiring diagrams)
```

The ROS side of the values and byte layouts is [`configs/bio/biobox.yaml`](../../../configs/bio/biobox.yaml). The
tests are in [`src/tests/ros2/firmware/biobox`](../../../src/tests/ros2/firmware/biobox).

## Flash

A person flashes and powers the board. New firmware switches mains-side loads through a relay: keep hands clear of
the Peltier, its heatsink and the 12 V wiring, and keep the 12 V switch in reach.

1. Arduino IDE or `arduino-cli` with the **esp32 Arduino core** (built with 4.0.0), board "AI Thinker ESP32-CAM", PSRAM enabled.
2. Copy `secrets.example.h` to `secrets.h` and fill in the WiFi name and password.
3. In `settings.h` set `BOX_ID` (1..4) and, if your network differs, `NET_PREFIX_*` and `NET_GATEWAY_4`. The IP is
   `NET_PREFIX.(68 + BOX_ID)`. Put the same ports and timeout in `configs/bio/biobox.yaml`: `rover test` fails
   when the two differ.
4. `RELAY_ACTIVE_LOW` is 1 for the HL-52S module (a channel closes when IN is LOW). Set 0 only for an active-high
   module. Both relay indicator LEDs must be off after boot.
5. Flash with a 3.3 V USB-serial adapter (IO0 to GND while resetting). The Serial Monitor (115200) prints the IP.

Wiring: [docs/biobox_diagrams.pdf](docs/biobox_diagrams.pdf), page 2.

## Check it from a laptop

```bash
python3 tools/biobox_bench.py 192.168.0.69 feed --frames 20 --save-dir frames
python3 tools/biobox_bench.py 192.168.0.69 set --led 1
python3 tools/biobox_bench.py 192.168.0.69 peltier --seconds 30
```

`peltier` repeats the command every quarter of the timeout and switches the Peltier off when it ends. **Fit a
heatsink and fan before switching the Peltier on.**

## Safety behaviour

- Both outputs are OFF at power-up.
- An output that is ON switches itself OFF when its "on" is not repeated within its timeout (`settings.h`). The
  Peltier's is 10 s, so a lost WiFi link or a stopped ROS node cannot leave it running.
- A command with a value other than 0 or 1, or of the wrong length, changes nothing and is answered with the
  state the board holds.
- A slow video client holds up only the video: the feed has its own task and the timeouts run in the main loop.
- The board takes commands without a camera, and keeps joining the WiFi until it succeeds.

## BIOBOX V1 carrier PCB (measured with a meter)

- J2 (4-pin): pins 2 and 3 are ESP32-CAM IO12 and IO13 (signals to the relay module). Pins 1 and 4 are not
  measured yet (expected GND and one more).
- J3: 5 V only (power for the relay module).
- 2-pin screw terminal: board power input (not measured).
- If the wrong relay switches, swap `LED_PIN` and `PELTIER_PIN` in `settings.h`.

## Notes

- Never commit `secrets.h`. A build without it uses `secrets.example.h`, and that board joins no network.
- Each socket has one client. A new connection replaces the old one.
- GPIO 12 and 13 are SD-card pins, so no SD card. GPIO 12 is a boot strapping pin and must be LOW at start-up. If
  the board does not boot with the relay connected, see the GPIO 12 section of docs/INTERFACE.md. Do not add a
  pull-down on an active-low relay input: it would hold the relay on.
- `capture_ms` of a frame is the board's uptime. It is not wall clock time: the driver maps it with the arrival time.
- The sketch is built by CI with `arduino-cli`. It has not run on a board: the bench test is still to be done.
