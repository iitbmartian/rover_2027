# rover_biobox

The driver of the biobox on the onboard computer: the TCP link to the ESP32-CAM board of the active box. Box
switching, the LED and Peltier, the assay and the panorama are in
[`rover_bio_control`](../../controls/bio/rover_bio_control/README.md). The board side is
[`firmware/esp32/biobox`](../../../firmware/esp32/biobox/README.md), and the link between them is described in
[INTERFACE.md](../../../firmware/esp32/biobox/docs/INTERFACE.md).

**Tested in software only**, against fake boards and the firmware's board logic compiled for the laptop. The first
run with a real board is still ahead.

<p align="center"><img src="diagrams/nodes.svg" alt="The board feeds biobox_driver, which publishes feed and board_state for rover_bio_control; box_supervisor calls connect_box"></p>

| Node | Does |
|---|---|
| `biobox_driver` | TCP client of the active board: frames from port 5000 to `feed`, `relay_commands` to port 5001, the board's state to `biobox/board_state`. `connect_box` picks the box |

Topic names stay the same when the box changes. Every name is in [contract.yaml](contract.yaml) and
[configs/bio/names.yaml](../../../configs/bio/names.yaml).

## Where things are

| Folder or file | Holds |
|---|---|
| `rover_biobox/biobox_driver/` | the feed and control sockets, the header and packet layouts, the board clock that stamps frames |
| `rover_biobox/settings.py` | the driver's files |
| `launch/biobox.launch.py` | starts the driver |
| `diagrams/` | the `.flow.yaml` source of the picture here |

## Run

```bash
ros2 launch rover_biobox biobox.launch.py
```

No box is connected at start. `box_supervisor` of `rover_bio_control` calls `biobox/connect_box` with the address of
the box from `box_addresses` in `configs/bio/biobox.yaml`.

## Settings

The driver reads [`configs/bio/nodes/biobox_driver.yaml`](../../../configs/bio/nodes/biobox_driver.yaml), and a
missing value stops the node and names it. The ports, packet layouts, Peltier timeout and `box_addresses` come from
[configs/bio/biobox.yaml](../../../configs/bio/biobox.yaml), read through `BoardFile` of `rover_configs`. The firmware
tests compare that file with `settings.h`.

## Open work

- The bench test on a real board, run by a person with `field:session`.

## Test

```bash
rover test rover_biobox
```

Suites: `src/tests/unit/hardware/rover_biobox` and `src/tests/ros2/hardware/rover_biobox`. `test_driver_with_board.py`
runs `biobox_driver` against the firmware's board logic compiled for the laptop
(`src/tests/ros2/firmware/biobox/host.cpp`) and needs gcc and g++.
