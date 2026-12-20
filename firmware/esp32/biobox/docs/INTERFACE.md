# BIOBOX board interface

What a ROS node must know to talk to a BIOBOX board. The numbers come from `settings.h` and the byte layouts from
[`configs/bio/biobox.yaml`](../../../../configs/bio/biobox.yaml). The behaviour is in `biobox_logic.cpp`, and
`rover test` fails when the board and the YAML differ.

## Address

Each board has a **static IP**: last octet = `NET_HOST_BASE` + `BOX_ID`, so box 1 is `.69` and box 4 is `.72`.
The board is the TCP server on both ports and serves **one client each**. A new connection replaces the old one.
Numbers are little endian.

| Port | Name | Direction | Carries |
|---|---|---|---|
| 5000 | `feed` | board to ROS | one packet per camera frame, every 1000 ms (1 Hz) |
| 5001 | `relay_commands` | both ways | packets `[type, length, data]`, `length` counts the data bytes |

## Feed

Each frame is a 13 byte header followed by the JPEG.

| Offset | Type | Field |
|---|---|---|
| 0 | uint8 | type, 16 |
| 1 | uint32 | `capture_ms`: the board's uptime in ms when it took the frame from the camera driver (the sensor exposed it up to one frame earlier) |
| 5 | uint32 | `sequence`: counts frames from 0 after each power up, a gap means a lost frame |
| 9 | uint32 | `jpeg_length`: bytes that follow |

The board has no wall clock. A driver time stamps a frame from `capture_ms`: it keeps the offset between the board's
uptime and its own clock (set at the first frame, lowered whenever a frame arrives sooner than it predicts), and
treats a smaller `sequence` than before as a reboot. Frames are 1600x1200 JPEGs, one per second (the board falls back to 640x480 without PSRAM).

## Control packets

| Type | Name | Direction | Data |
|---|---|---|---|
| 1 | `relay_command` | ROS to board | `led`, `peltier`: uint8 each, 0 or 1 |
| 2 | `state_request` | ROS to board | `token`: uint8 |
| 3 | `state` | board to ROS | `token`, `led`, `peltier`: uint8 each |

- A `relay_command` sets both outputs. A value other than 0 or 1, or a length other than 2, changes nothing.
- A `state` answers a `state_request` and repeats its `token`. The board also sends one with token 0 when a client
  connects, when an output changes (a timeout included) and after a command it refused. A client compares it with what
  it asked for, and treats it as the truth.
- A packet of another type is ignored. A length above 8 means the stream is out of step: the board closes the socket.
- A client that does not read the socket loses state packets, never the board's timeouts.

## Command timeout (safety, important)

An output that is ON switches itself **OFF** when it has not been sent an "on" for its timeout:

| Output | Timeout | Meaning |
|---|---|---|
| LED | `LED_COMMAND_TIMEOUT_MS` = 0 | never times out |
| Peltier relay | `COMMAND_TIMEOUT_MS` = 10000 | off after 10 s without a `relay_command` with `peltier` 1 |

A controller that wants the Peltier on repeats `relay_command` every 2 to 3 s, at most a quarter of the timeout.
When ROS dies, the WiFi drops or the socket closes, the Peltier is off 10 s later. A command with `peltier` 0 switches
it off at once. Do not toggle the relay faster than once every few seconds.

Both outputs are OFF at power-up and after every reset.

## Hardware pins and the GPIO 12 boot risk

`LED_PIN` is GPIO 12 (relay IN1) and `PELTIER_PIN` is GPIO 13 (relay IN2), as routed by the BIOBOX V1 carrier PCB.
Swapping them is a change in `settings.h`.

GPIO 12 (MTDI) decides the flash voltage at boot and must be LOW. The relay module feeds its opto-coupler from 5 V
through the IN pin, so with the module connected the pin can be pulled HIGH while the ESP starts. Symptoms: the board
does not boot or boot-loops, the Serial Monitor shows `flash read err, 1000` or `invalid header: 0xffffffff`, and it
works again with the GPIO 12 wire unplugged. Then (1) move that relay input to a harmless pin (GPIO 2, 4, 14 or 15)
with a jumper wire and change `LED_PIN`, or (2) power the relay module only after the ESP has booted. Do not burn the
ESP32 flash-voltage efuse unless you are sure: it cannot be undone.

## Failure behaviour to expect

- Board unreachable: a connect times out. Use a timeout of about 3 s and retry.
- A socket closes (WiFi drop, a stalled client, a bad packet): reconnect after a short delay.
- A second connection to a port replaces the first.
