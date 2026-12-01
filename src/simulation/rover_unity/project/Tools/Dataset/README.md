# Unity + X2 dataset pipeline — runbook

Hammer / mallet / ArUco detection data from `mars_1`, plain Unity and repainted by
Reactor X2. Record each trajectory once in Unity, replay it into X2 once per scenario,
carry Unity's boxes over to the X2 frames, build a YOLO dataset.
Design and decisions: not ported yet.

```
Unity (Tools > Dataset > Record Trajectory)
   └─ <root>/<traj>/  meta.json · unity/rgb/*.jpg · unity/labels/*.txt · unity/boxes.csv · unity/frames.csv
X2 web app (Source: Recorded · Dataset batch)
   └─ <root>/<traj>/x2/<prompt>/  rgb/*.jpg · out_frames.csv · src_frames.csv · session.json
align_x2.py
   └─ <root>/<traj>/x2/<prompt>/  align.csv · labels/*.txt · boxes.csv · align_summary.json · qa_contact.jpg
build_yolo_dataset.py
   └─ <out>/  images/{train,val,test} · labels/... · data.yaml · manifest.csv
```

`<root>` defaults to `Datasets/sequences` next to Assets. To use another drive, set
it in **both** places: the *Output root* field in the Unity window, and
`DATASET_ROOT=/path` in the web app's `.env.local`
(restart `npm run dev` after editing). Every writer stops at a free-disk floor:
1.5 GB by default (`DATASET_MIN_FREE_GB` in the app, *Stop below free GB* in Unity).

## 0. Once

- Unity Hub must be signed in, or the editor (and batch mode) reports *"No valid Unity
  Editor license found"*.
- The X2 key is already in `my-world/.env.local` (`REACTOR_API_KEY`). Never commit or share it.
- Use Chrome or Edge for the web app (the recorder needs `requestVideoFrameCallback`).

## 1. Record trajectories (Unity, free)

Open `mars_1`, then **Tools > Dataset > Record Trajectory**. Set seed, duration (60 s), and
press **Record**. Play starts, the objects are scattered beside a seeded route, the rover
drives it, every frame is saved, and Play stops by itself. One seed = one trajectory
(`traj_s0007`). It refuses to overwrite an existing one.

First batch: three trajectories, e.g. seeds 1, 2, 3 × 60 s ≈ 1440 frames ≈ 170 MB each.

Headless alternative (Unity must not have the project open):
```bash
~/Unity/Hub/Editor/6000.1.17f1/Editor/Unity -batchmode -projectPath <this project> \
  -executeMethod SynthCapture.EditorTools.RecordTrajectoryCli.Record \
  -scene Assets/Scenes/mars_1.unity -seed 1 -duration 60 -logFile /tmp/rec.log
```
Check: `meta.json` says `"outcome": "complete"` and the frame count, and
`python3 ../../inspect_dataset.py`-style spot checks of `unity/labels` look right.

## 2. Calibrate the X2 path once (a few seconds of credits)

```bash
# record a 10 s calibration sequence <root>/calib_counter in Unity, then start the X2 web app
# (external, not part of this repository) on http://localhost:3000
```
In the app: **Connect** → Source **Recorded** → pick `calib_counter` → **Load** → in
*Dataset batch* tick only **B00** → **Run batch** (confirm the estimate). Then:
```bash
python3 Tools/Dataset/align_x2.py <datasets>/sequences/calib_counter
```
This writes `<root>/calibration.json`: X2's output size and geometry (stretch or crop),
start latency, latency drift with keep-backlog on, output frame rate. Every frame of
the calibration clip carries its own number, so `x2/B00/rgb/*.jpg` can also be checked by eye.

## 3. Repaint the trajectories (X2, billed per second)

Same app: Source **Recorded** → pick a trajectory → **Load** → *Dataset batch*: the 8
scenario prompts are pre-ticked (B00 L10 A21 E33 S41 N50 T61 X70) → **Run batch**. It
states the estimated session time and asks first. Keep the tab in front while it runs.
Finished runs are skipped next time, so a cancelled or failed batch just resumes.
Use **Preview** first (free): it plays the trajectory into the canvas with no model.

## 4. Align and check

```bash
python3 align_x2.py <root>/traj_s0001          # all finished runs of that trajectory
```
Per run it prints accepted / saved, similarity, latency and geometry, and writes
`qa_contact.jpg`. **Look at every contact sheet** before building the dataset. A run with a
low acceptance rate means X2 changed geometry under that prompt; its rejected frames are
simply left out.

`python3 test_align_x2.py <a trajectory>` re-runs the aligner self-test (a fake X2 run
with restyling, a crop, growing latency and corrupted frames; it must pass all checks).

## 5. Build the YOLO dataset

```bash
python3 build_yolo_dataset.py <root> --out <datasets>/yolo_x2
```
Split by trajectory (last one → val; with five or more, also one → test), images
hard-linked (no extra disk), `manifest.csv` lists the source and scenario of every image.
Options: `--unity-every N`, `--prompts B00,A21`, `--no-unity`, `--split a=train,b=val`.

## Files

| File | Role |
|---|---|
| `Assets/SynthCapture/TrajectoryRecording.cs` | Orchestrates a recording; writes `meta.json` last |
| `Assets/SynthCapture/SequenceRecorder.cs` | Per-frame JPEG, YOLO txt, `boxes.csv`, `frames.csv` |
| `Assets/SynthCapture/InstanceLabeler.cs` | Occlusion-correct boxes from an ID-mask render (shared with `YoloCapture`) |
| `Assets/SynthCapture/ObjectScatter.cs`, `TrajectoryDriver.cs` | Seeded object layout beside a seeded route; Ackermann route following |
| `Assets/SynthCapture/Editor/RecordTrajectoryWindow.cs` | The menu window and the batch entry point |
| `my-world/app/lib/sequence.ts`, `recorder.ts` | Replay into X2 at exact fps; save the output with timing |
| `my-world/app/components/SequenceSource.tsx`, `BatchRunner.tsx` | The "Recorded" source and the batch runner |
| `my-world/app/api/seq/...`, `api/record` | Serve frames; write runs (validated paths, disk floor, no overwrite of finished runs) |
| `align_x2.py`, `test_align_x2.py`, `build_yolo_dataset.py` | This folder |
