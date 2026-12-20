# Port plan: rover_biobox

Status: built on 2026-12-16, with the decisions listed under Decisions. Uncommitted, waiting for the person.

## Summary

The biobox is a box of four test tubes that an ESP32-CAM watches, with an LED and a Peltier switched by a relay.
Up to four boxes exist, and one is active at a time. The board's firmware is in `firmware/esp32/biobox`: it sends
time stamped JPEG frames at 5 Hz on TCP port 5000, and it takes LED and Peltier commands on port 5001. This plan is
the onboard side, six nodes in two Python packages: `biobox_driver` in `src/hardware/rover_biobox`, and the other five in
`src/controls/bio/rover_bio_control`:

| Node | Job |
|---|---|
| `biobox_driver` | talks to the active board: publishes `feed`, forwards relay commands, reports the board's state |
| `box_supervisor` | switches the active box (`SelectBox` action), and operates the LED and Peltier for the dashboard |
| `assay_supervisor` | runs an assay (`AssayRun` action): one frame every `sample_period`, stored with its readings, plotted |
| `assay_model` | estimates each tube's concentration in one frame, with a small CNN per tube |
| `panorama_supervisor` | takes a panorama (`TakePanorama` action): turn the camera, wait, take a photo, N times |
| `panorama_stitcher` | stitches the photos: feature matching, then known pan angles, then a crop to 1:3 |

The assay plot, the panorama stitch and the tube box tool come from the team's earlier biobox code, with its
behaviour kept and its tests as characterization tests.

## Decisions

| Topic | Decision |
|---|---|
| Place | the driver opens the sockets, so it is in `src/hardware/rover_biobox`. The rest closes the loop on the LED and Peltier, or processes frames, so it is in `src/controls/bio/rover_bio_control` (moved there on 2026-12-20, after review) |
| Files | every value and name is below `configs/bio/` (`names.yaml`, `biobox.yaml`, `nodes/<node>.yaml`), found through `ConfigFiles`. `BoardFile` of `rover_configs` reads `biobox.yaml` for both packages |
| One box at a time | topic names never change. `biobox/active_box` (latched) says which box `feed` comes from, 0 during a switch |
| Box switch | the old box's LED and Peltier are switched off and confirmed, then the driver connects, then the first frame arrives. Refused during an assay run |
| Box addresses | `box_addresses` in `configs/bio/biobox.yaml`, checked against the firmware's `settings.h` |
| LED and Peltier | the dashboard publishes the wanted state on `biobox/output_request`. `box_supervisor` repeats the Peltier "on" every quarter of the board's 10 s timeout until an off request or `max_on_time`. `biobox/output_state` shows what the board confirmed |
| Assay sampling | only during a run, every `sample_period` (1.0 s), the newest frame. No queue: a sample is skipped while the last estimate is pending |
| Storage | one folder per run: `readings.csv`, `frames/frame_<stamp>.jpg`, `plot.png` |
| Model | the same small CNN for every tube, weights per tube, run with OpenCV DNN from ONNX files. No weights gives NaN, never a guess. The PyTorch definition and the ONNX export are tools off the rover. Training waits for labelled data |
| Panorama | the camera is another rover camera, whose driver is missing. The pan angles, N, T and the camera's field of view are unknown and stay placeholders until measured |
| Interfaces | `rover_msgs` gains 3 messages, 3 services and 4 actions, and depends on `sensor_msgs` |

## Not doing

- Training the network, and anything that needs labelled data.
- The dashboard. It only publishes `biobox/output_request` and reads the state topics.
- The panorama camera's driver, and whatever turns the camera.
- Board firmware changes.

## Unknown, kept unknown

| Value | Where | Who sets it |
|---|---|---|
| tube box positions per box | `configs/bio/nodes/assay_model.yaml` | a person, with `tools/draw_tube_boxes.py` |
| tube units, trained weights | `configs/bio/nodes/assay_model.yaml` | whoever trains the model |
| `max_on_time` of the Peltier | `configs/bio/nodes/box_supervisor.yaml` | a person, after a bench test |
| `frame_count`, `frame_period`, `angles_deg`, `hfov_deg` | `configs/bio/nodes/panorama_*.yaml` | a person, once the camera is fitted |

## Result

Built and checked on 2026-12-16 on Ubuntu 24.04 with Jazzy, without Docker, so the container checks did not run.

| Check | Result |
|---|---|
| `rover build rover_msgs rover_biobox`, clean | passed, 28 packages |
| `rover test unit rover_biobox rover_msgs` | 166 and 27 passed; 3 skipped without PyTorch (they passed with it on 2026-12-15) |
| `rover test ros2 rover_biobox` | 85 passed, `test_driver_with_board.py` against the compiled board logic included |
| `src/tests/ros2/firmware/biobox` | 12 passed; the firmware build skipped, no arduino-cli |
| ruff, `lint_msgs.py`, `find_duplicates.py` | clean |
| `rover check --rules` | clean for this change; `node_member_check` fails on `rover_can/test_can_manager.py:120` (existing), git-lfs not installed |
| Independent review | three rounds; the last found no blocker, and its findings were fixed |

Changes from the plan:
- `test_talk.py` keeps its stand-in bridge: its state request carries a token that `BioboxOutputs` has no field
  for. `test_driver_with_board.py` tests `biobox_driver` against the compiled board logic instead.
- `box_supervisor` `connect_timeout` is 7.0 s: the driver connects the feed, then the control socket, at up to
  3 s each.
- A refused `SelectBox` goal is accepted and then aborted, so its result carries the reason.
- The CNN's mean and standard deviation are inside the exported ONNX graph, not in `CnnInput`.
- `box_addresses` is a list, and the number of boxes is its length.
- The six node files sit in `configs/bio/nodes/`, `configs/bio/nodes/` and `configs/bio/nodes/`: `docs/structure/folders.md`
  nests a `config/` past about 5 files by feature.

Only hardware can show: real frames and stamps, the tube boxes, the Peltier and LED on the relays, and Wi-Fi drops.
A person runs the bench test with `field:session`.
