# Synthetic YOLO capture for Unity 6 + URP

A minimal replacement for Perception's Bounding Box 2D labeler. No render
pipeline conversion needed beyond the URP you already have.

## Install

Copy the `SynthCapture` folder into `Assets/`. The layout must stay:

```
Assets/SynthCapture/DatasetLabel.cs
Assets/SynthCapture/YoloCapture.cs
Assets/SynthCapture/Shaders/IdMask.shader
Assets/SynthCapture/Editor/DatasetLabelTools.cs   <- must be under an "Editor" folder
```

## Steps

1. **Migrate your labels first, while Perception is still installed.**
   `Tools > Synthetic Capture > Label Tools` → *Convert Perception Labeling
   components in scene*. This copies the first label from each Perception
   `Labeling` component onto a `DatasetLabel`. Do it for every scene you capture.
   Then *Log class counts in scene* to sanity check.

2. **Remove Perception.** `Window > Package Manager > In Project > Perception >
   Remove`. This is what stops `Application.Quit()` on Play. Also delete the now
   orphaned `PerceptionCamera` components from `left_cam` and `right_cam`.

3. **Add the capturer.** Create an empty GameObject, add `YoloCapture`, drag
   `left_cam` and `right_cam` into the Cameras list. Set resolution, start frame
   and frame interval (the defaults mirror your Perception settings: start at
   frame 50, fixed 0.0166 s timestep).

4. **Press Play.** Output lands in `<project>/Datasets/yolo`:

```
Datasets/yolo/
  data.yaml                 <- feed this straight to ultralytics
  classes.txt
  images/train/left_cam_000000.png
  labels/train/left_cam_000000.txt
```

Each label line is `class_id cx cy w h`, normalised 0 to 1, origin top-left.

5. **Verify before training.** Turn on *Save Debug Mask* for a short run and
   look at one `*_mask.png`: every labelled object should be one flat colour,
   everything else black. If a labelled object is black in the mask, its
   `DatasetLabel` is not an ancestor of its Renderers.

## How the boxes are made

Each capture renders the scene twice. The second pass swaps every material for
a flat unlit colour: a unique colour per labelled instance, black for
everything else including terrain, so the box comes from pixels the camera can
actually see. Objects hidden behind a ridge or another rover part are correctly
dropped or tightened, which projecting bounds corners would not do.

Antialiased edge pixels do not match any instance colour exactly and are
ignored, so boxes can be up to one pixel tight. That is harmless for training.

## Safety

- `captureEnabled` is **off by default**. With it off, Play writes nothing and the
  capturer does not override the timestep. Tick it only for a capture run.
- `minFreeDiskGB` (default 3) stops capture automatically when the output drive gets low.
  Also consider setting `maxCaptures`, since 0 means "never stop".

## Tuning

- `minVisiblePixels` (default 25) drops barely visible objects. Raise it if your
  dataset is full of 3-pixel slivers.
- `maxCaptures` > 0 stops Play mode automatically after N frames per camera.
- For a standalone Linux build, assign the `IdMask` shader to the *Mask Shader*
  field, or add it to `Project Settings > Graphics > Always Included Shaders`,
  otherwise `Shader.Find` returns null in the build.
- Set `split` to `val` for a second run to build a validation set.
