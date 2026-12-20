# rover_bio_control

Control of the biobox on the onboard computer. It switches between up to four boxes, operates each box's LED and
Peltier for the dashboard, runs assays on the tube colours, and takes panoramas. The link to the ESP32-CAM of the
active box is `biobox_driver` of [`rover_biobox`](../../../hardware/rover_biobox/README.md), which this package calls
and listens to. The board side is [`firmware/esp32/biobox`](../../../../firmware/esp32/biobox/README.md).

**Tested in software only**, against fake drivers, synthetic images and the firmware's board logic compiled for the
laptop. The first run with a real board is still ahead. Until a trained model exists, every concentration is NaN.

**Warning: the Peltier heats one side as it cools the other.** Without a heatsink and fan it overheats within
minutes. Fit both before a Peltier request, and keep the 12 V switch in reach. `box_supervisor` turns it off after
`max_on_time`, and the board turns it off 10 s after the last "on", so a stopped ROS stack leaves it off.

<p align="center"><img src="diagrams/nodes.svg" alt="box_supervisor picks the box through biobox_driver; assay_supervisor samples the feed through assay_model; panorama_supervisor and panorama_stitcher make the panorama"></p>

| Node | Does |
|---|---|
| `box_supervisor` | `SelectBox` action: makes one box active. Switches the LED and Peltier for the dashboard |
| `assay_supervisor` | `AssayRun` action: sends the newest frame to `assay_model` every `sample_period`, publishes and stores the readings |
| `assay_model` | `EstimateConcentration` service: cuts out each tube and runs its CNN (ONNX through OpenCV) |
| `panorama_supervisor` | `TakePanorama` action: N frames `frame_period` apart from `panorama_camera`, then a stitch |
| `panorama_stitcher` | `StitchPanorama` action: feature matching, then the known pan angles, then a crop to 1:3 |

Topic names stay the same when the box changes. Every name is in [contract.yaml](contract.yaml) and
[configs/bio/names.yaml](../../../../configs/bio/names.yaml).

## Where things are

| Folder or file | Holds |
|---|---|
| `rover_bio_control/box_supervisor/` | box addresses, the switch steps, the LED and Peltier keeper |
| `rover_bio_control/assay/` | tube boxes, the estimator, the CNN runner (`cnn/`), the `assay_model` node |
| `rover_bio_control/assay_supervisor/` | the sampler, the run folder, the reading history and its plot |
| `rover_bio_control/panorama/`, `panorama_supervisor/` | the stitcher and its node, the capture plan and steps |
| `rover_bio_control/storage/`, `settings.py` | stamped folders; each node's files |
| `tools/` | `draw_tube_boxes.py`, and `cnn/` to define and export the CNN off the rover (needs PyTorch) |
| `diagrams/` | the `.flow.yaml` sources of the pictures here |

## Selecting a box

One box is active at a time. `biobox/active_box` (latched) holds it, and 0 before the first switch, during a switch
and after a failed one.

<p align="center"><img src="diagrams/box_switch.svg" alt="SelectBox: refused during a run or switch, else active_box 0, the old box off, connect_box, then a new frame makes the box active"></p>

A refused goal ends at once with `success: false` and the reason. An off that the old box leaves unconfirmed is named
in the result, and the switch goes on: the board's 10 s timeout turns its Peltier off.

## LED and Peltier

The dashboard publishes the wanted state on `biobox/output_request` (`BioboxOutputs`: box, led, peltier).
`box_supervisor` acts on it only for the active box and outside a switch, and logs every other request.

| Output | Behaviour |
|---|---|
| LED | on or off at once, no timeout |
| Peltier | "on" repeated every `command_timeout / 4` (2.5 s) until an off request or `max_on_time` |
| `biobox/output_state` | the wanted state, `confirmed` only while the board answers each command within `confirm_timeout` |

## Assay and panorama

An assay starts with an `AssayRun` goal and ends on cancel. Each `sample_period` the newest `feed` frame goes to
`assay_model`; a frame no newer than the last one counts as stale. Each run writes `run_<YYYYmmdd_HHMMSS>_box<N>/`
below `output_folder`: `readings.csv` (one row per tube per sample, flushed as it comes), `frames/` and `plot.png`.
A goal is refused while no box is active, while `assay_model` is down and during another run. The reason is in the
log only, because `AssayRun` has no message field.

A panorama takes `frame_count` frames. Before each one, `panorama_supervisor` publishes the pan angle on
`biobox/pan_target` when `angles_deg` lists one. The stitch writes `attempt_<YYYYmmdd_HHMMSS>/` and aborts after
`stitch_timeout`.

## Run

```bash
ros2 launch rover_biobox biobox.launch.py                # the driver
ros2 launch rover_bio_control bio_control.launch.py      # nodes:=box_supervisor,assay_model starts some
ros2 action send_goal /biobox/select_box rover_msgs/action/SelectBox "{box: 1}"
ros2 topic pub --once /biobox/output_request rover_msgs/msg/BioboxOutputs "{box: 1, led: true, peltier: false}"
ros2 action send_goal --feedback /biobox/run_assay rover_msgs/action/AssayRun "{}"   # Ctrl-C ends the run
ros2 action send_goal --feedback /biobox/take_panorama rover_msgs/action/TakePanorama "{}"
```

## Settings

Each node reads its file in [`configs/bio/nodes/`](../../../../configs/bio/nodes/), and a missing value stops the
node and names it. The ports, packet layouts, Peltier timeout and `box_addresses` come from
[configs/bio/biobox.yaml](../../../../configs/bio/biobox.yaml), read through `BoardFile` of `rover_configs`. These
values are placeholders until someone measures them:

| Value | File | How to set it |
|---|---|---|
| `tube_boxes.box<N>.<tube>` | `configs/bio/nodes/assay_model.yaml` | `python3 tools/draw_tube_boxes.py <frame.jpg> --box N` prints the block |
| `model.<tube>.weights`, `model.<tube>.unit` | `configs/bio/nodes/assay_model.yaml` | export trained weights with `tools/cnn/export_onnx.py` |
| `max_on_time` | `configs/bio/nodes/box_supervisor.yaml` | after a bench test of the Peltier with its heatsink |
| `frame_count`, `frame_period`, `angles_deg` | `configs/bio/nodes/panorama_supervisor.yaml` | once the panorama camera and its mount are fitted |
| `hfov_deg` | `configs/bio/nodes/panorama_stitcher.yaml` | from the panorama camera's lens |

Every tube uses the same CNN, defined in `tools/cnn/concentration_cnn.py`: 62 977 parameters, a square RGB input of
`cnn_input_size` (64) px. Its normalisation is inside the exported graph.

## Open work

- The panorama camera has no driver yet, so nothing publishes `panorama_camera`, and nothing turns the camera to
  `biobox/pan_target`.
- The bench test on a real board, run by a person with `field:session`.

## Test

```bash
rover test rover_bio_control
```

Suites: `src/tests/unit/controls/bio/rover_bio_control` and `src/tests/ros2/controls/bio/rover_bio_control`.
`test_concentration_cnn.py` needs PyTorch and is skipped without it.
