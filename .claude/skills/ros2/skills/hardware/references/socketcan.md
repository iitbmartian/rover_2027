# SocketCAN

Linux presents each CAN controller as a network interface. Applications open raw sockets, and every socket on an
interface receives the matching frames. CAN is broadcast: an identifier names a message, and the lowest identifier
wins arbitration.

## Virtual bus

The commands on this page and the socket example are unverified.

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up
candump vcan0                      # terminal 1
cansend vcan0 123#DEADBEEF         # terminal 2
sudo ip link delete vcan0
```

The commands need the `vcan` kernel module and `NET_ADMIN`. A container shares the host kernel, so the host must
have the module. Docker Desktop on Windows may lack it.

## Real interface

```bash
sudo ip link set can0 type can bitrate <bit/s> restart-ms 100
sudo ip link set can0 up
ip -details -statistics link show can0
```

A wrong bit rate puts error frames on a live bus and can push other boards into bus-off, which stops their
commands and feedback. Take the rate from the project's CAN documentation, and have a person connect with
actuators unpowered. Add `listen-only on` to observe without transmitting or acknowledging, where the driver
supports it.

`cansend` and `cangen` write straight to the bus, so a board may act on the frame and move an actuator. Use them on
`vcan`; on a real bus a person approves each frame and stands clear.

`restart-ms` restarts a controller after bus-off. A restarted node resumes transmitting, so boards and drivers must
require a fresh command before motion. With `restart-ms 0`, a person restarts with
`sudo ip link set can0 type can restart` after fixing the cause.

## can-utils

| Tool | Does |
|---|---|
| `candump can0` | show frames; `-l` logs to a file; `can0,100:7F0` filters by id and mask |
| `candump -tz can0,0:0,#FFFFFFFF` | frames plus error frames |
| `cansniffer can0` | show bytes that change |
| `canplayer -I log vcan0=can0` | replay a `can0` log onto `vcan0` |
| `cangen vcan0` | generate traffic |
| `canbusload can0@<bit/s>` | bus load |

## Controller states

| State | Meaning | Look at |
|---|---|---|
| ERROR-ACTIVE | normal | |
| ERROR-WARNING, ERROR-PASSIVE | error counters rising | wiring, termination, bit rate, a missing second node |
| BUS-OFF | controller has left the bus | the cause first, then restart |
| STOPPED | interface down | `ip link set ... up` |

A bus needs 120 ohm termination at each of its two far ends: about 60 ohm across CANH and CANL with power off. A
single node on a bus gets no acknowledgement and keeps retransmitting.

## Writing a socket

```python
import socket
import struct

class CanSocket:
    """One classic CAN socket on one interface, such as CanSocket('vcan0')."""

    FRAME = struct.Struct('=IB3x8s')                  # struct can_frame, classic CAN

    def __init__(self, interface: str, timeout_s: float = 0.1):
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((interface,))
        self._sock.settimeout(timeout_s)

    def send(self, can_id: int, data: bytes) -> None:
        if len(data) > 8:
            raise ValueError(f'a classic frame holds 8 bytes, got {len(data)}')
        self._sock.send(self.FRAME.pack(can_id, len(data), data.ljust(8, b'\x00')))

    def close(self) -> None:
        self._sock.close()
```

- The identifier carries flags: `CAN_EFF_FLAG` (29-bit), `CAN_RTR_FLAG`, `CAN_ERR_FLAG`. Mask them off before use.
- The bus has no byte order: the protocol defines it.
- Set receive filters per socket (`CAN_RAW_FILTER`).
- Request error frames with `CAN_RAW_ERR_FILTER`; they are off by default. Python 3.12's `socket` lacks this
  constant, so take its value from `linux/can/raw.h`.
- A socket receives frames sent by other sockets on the same host (loopback), and by itself only with
  `CAN_RAW_RECV_OWN_MSGS`.
- A full transmit queue gives `ENOBUFS`: lower the rate or raise `txqueuelen`, and count the drops.
- CAN FD uses `struct canfd_frame`, up to 64 bytes, after enabling `CAN_RAW_FD_FRAMES`.

## ros2_socketcan

An existing bridge from Autoware, in two lifecycle nodes publishing and subscribing `can_msgs/msg/Frame`:

```bash
ros2 launch ros2_socketcan socket_can_receiver.launch.py interface:=vcan0    # from_can_bus
ros2 launch ros2_socketcan socket_can_sender.launch.py interface:=vcan0      # to_can_bus
```

The receiver launch configures and activates by default and takes `filters` in candump syntax. Check whether the
project has its own CAN node before adding this one: the bus keeps one owner.

## Faults

| Symptom | Check | Fix |
|---|---|---|
| `No such device` | `ip link show` | create or bring up the interface; match the name |
| `Network is down` | link state | `ip link set ... up`, or restart after bus-off |
| `ENOBUFS` on send | state, statistics | fix the bus fault or lower the rate |
| interface up, nothing received | `candump`, filters, bit rate | wiring, rate, receive filter |
| error counters climb | `ip -details -statistics` | termination, ground, rate, sample point |
| drops under load, small SPI controllers such as MCP2515 | RX overrun count | lower the load, filter in hardware, use a better adapter |

The MCP2515 has two receive buffers, so bursts can overflow it (unverified here).

## Sources

- [SocketCAN, Linux kernel documentation](https://www.kernel.org/doc/html/latest/networking/can.html)
- [can-utils](https://github.com/linux-can/can-utils)
- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan)

Rewritten for rover_2027 in new wording from the Linux kernel documentation (kernel documentation terms), can-utils
(GPL-2.0 or BSD-3-Clause) and ros2_socketcan ([Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0)), by their
authors. Changed from the original. Checked 2026-12-07 for Jazzy.
