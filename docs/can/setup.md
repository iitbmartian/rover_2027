# Setting up CAN on the Pi

Values and checks behind the short steps in the [package README](../../src/hardware/can_bus/rover_can/README.md#set-up-the-pi-once).
Back to the [CAN overview](README.md).

## config.txt

In `/boot/firmware/config.txt`, then reboot:

```
dtparam=spi=on
dtoverlay=mcp2515-can0,oscillator=<crystal Hz>,interrupt=<GPIO>
```

Read both values off the board and its wiring, do not copy them from elsewhere: `oscillator` is the frequency
printed on the crystal next to the MCP2515 (a wrong one gives a wrong bit rate), `interrupt` the GPIO wired to INT.
`/boot/firmware/overlays/README` lists the options. The second bus needs its own overlay line. Check with
`dmesg | grep mcp251x`.

## setup_can.sh

It brings up every bus of `configs/can/buses.yaml` (`--bus can1`: one of them), reads each one's interface, `bitrate`,
`restart_ms` and `txqueuelen` there, and `irq_priority` from `configs/can/driver.yaml` (`--buses FILE`, `--params FILE`
and `--channel NAME` override; `--dry-run` prints the commands). For a virtual bus: `setup_can.sh --channel vcan0`.
Run it after every boot and after an interface was taken down.

`txqueuelen` is 4: the kernel queue holds about 1 ms of frames at 500 kbit/s, so a frame that waits there is never
older than that. The driver tries again when the queue is full ([latest command wins](driver.md#latest-command-wins)).

## Real-time limits

Threads, pinning and priorities: [architecture](architecture.md#threads-and-priorities). The user running the node
needs the `rtprio` limit in `/etc/security/limits.d/` (the test Pi used 90).
