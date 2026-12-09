# Files of the dataset pipeline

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
