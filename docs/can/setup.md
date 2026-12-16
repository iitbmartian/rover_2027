# Setting up CAN on the Pi

Values and checks behind the short steps in the [package README](../../src/hardware/can_bus/rover_can_bus/README.md#set-up-the-pi-once).
Back to the [CAN overview](README.md).

## config.txt

Each bus is an MCP2515 on SPI. The kernel needs one device tree overlay per chip, in `/boot/firmware/config.txt`, and a
reboot:

```
dtparam=spi=on
dtoverlay=mcp2515-can0,oscillator=<crystal Hz>,interrupt=<GPIO>
```

Read both values off the board and its wiring. `oscillator` is the frequency printed on the crystal next to the
MCP2515, because the kernel derives the bit timing from it and a wrong value gives a wrong bit rate. `interrupt` is
the GPIO wired to INT. `/boot/firmware/overlays/README` lists the options. The second bus needs its own overlay line.
`dmesg | grep mcp251x` shows whether each chip was found.

## setup_can.sh

An interface does not carry settings across a boot, so the script sets them each time:

1. It reads the interface, `bitrate`, `restart_ms` and `txqueuelen` of each bus from `configs/can/buses.yaml` and
   `irq_priority` from `configs/can/driver.yaml` (`--bus NAME` for one bus, `--buses FILE`, `--params FILE` and
   `--channel NAME` override, `--dry-run` prints the commands).
2. It takes the interface down, sets `type can bitrate <bitrate> restart-ms <restart_ms>` and `txqueuelen`, and brings
   it up.
3. It finds the interrupt thread of the MCP2515 (`irq/<number>-...`, which exists only while the interface is up) and
   raises it to `SCHED_FIFO` at `irq_priority`.
4. For a virtual bus (`--channel vcan0`) it creates the interface and sets `txqueuelen`; there is no bit rate and no
   interrupt.

Each bus is brought up by its own run, so a missing interface does not stop the others, and the script then names the
buses that failed. It needs root. Run it after every boot and after an interface was taken down.

`txqueuelen` is 4: the kernel queue holds about 1 ms of frames at 500 kbit/s, and a frame in it cannot be called back,
so the queue length is the age of the oldest command a board can still get. The driver tries again when the queue is
full ([latest command wins](driver.md#latest-command-wins)).

`restart_ms` makes the kernel restart a controller 100 ms after bus-off, so a bus recovers by itself.

## Real-time limits

The driver sets `SCHED_FIFO` for its two threads. The user running the node needs an `rtprio` limit in
`/etc/security/limits.d/` (the test Pi used 90), otherwise the driver warns and runs at normal priority. Threads,
pinning and priorities: [architecture](architecture.md#threads-and-priorities).
