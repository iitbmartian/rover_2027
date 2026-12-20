"""PanoramaStitcher keeps the behaviour of ABex abex/panorama.py (tests/test_panorama.py)."""

import json

import cv2
import numpy as np
import pytest
from rover_bio_control.panorama.panorama_stitcher import (
    PanoramaSettings,
    PanoramaStitcher,
    crop_black_borders,
    enforce_aspect,
)
from rover_bio_control.storage.stamped_folder import StampedFolder

pytestmark = pytest.mark.unit

ABEX = PanoramaSettings(hfov_deg=60.0, max_width=1280, min_aspect=3.0)


class PanScene:
    """A wide synthetic scene cut into overlapping frames, as ABex abex/synthetic.py makes them."""

    @staticmethod
    def scene(width=3000, height=400, textured=True, seed=0):
        rng = np.random.default_rng(seed)
        grad = np.linspace(90, 160, height, dtype=np.float32)[:, None, None]
        img = np.repeat(np.repeat(grad, width, axis=1), 3, axis=2)
        if textured:
            for _ in range(400):
                colour = tuple(int(v) for v in rng.integers(0, 255, 3))
                cx, cy = int(rng.integers(0, width)), int(rng.integers(0, height))
                if rng.random() < 0.5:
                    cv2.circle(img, (cx, cy), int(rng.integers(5, 40)), colour, -1)
                else:
                    corner = (cx + int(rng.integers(10, 60)), cy + int(rng.integers(10, 60)))
                    cv2.rectangle(img, (cx, cy), corner, colour, -1)
        return np.clip(img, 0, 255).astype(np.uint8)

    @staticmethod
    def frames(scene, count=6, frame_w=640, hfov_deg=60.0):
        """(frames, angles in deg) that agree with hfov_deg."""
        px_per_deg = frame_w / hfov_deg
        step = (scene.shape[1] - frame_w) // (count - 1)
        starts = [i * step for i in range(count)]
        return [scene[:, x : x + frame_w].copy() for x in starts], [x / px_per_deg for x in starts]


def attempt(root):
    return StampedFolder.create(root, "attempt")


def test_enforce_aspect_crops_height_only():
    out = enforce_aspect(np.zeros((500, 1200, 3), np.uint8), 3.0)
    assert out.shape[1] == 1200 and out.shape[1] / out.shape[0] >= 3.0


def test_the_border_crop_never_collapses_the_image():
    img = np.zeros((400, 1200, 3), np.uint8)
    skewed = np.array([[0, 300], [300, 0], [1200, 100], [900, 400]], np.int32)
    cv2.fillPoly(img, [skewed], (120, 120, 120))
    out = crop_black_borders(img)
    assert out.shape[0] * out.shape[1] >= 0.5 * 400 * 1200


def test_a_normal_black_border_is_removed():
    img = np.zeros((400, 1200, 3), np.uint8)
    img[20:380, 15:1185] = 120
    out = crop_black_borders(img)
    assert out.min() > 0 and out.shape[0] >= 340


def test_a_textured_scene_stitches_by_features_wide_enough(tmp_path):
    frames, angles = PanScene.frames(PanScene.scene(textured=True))
    result = PanoramaStitcher(ABEX).stitch(frames, angles, attempt(tmp_path))
    assert result.ok and result.method == "features" and result.aspect >= 3.0
    assert (result.folder / "panorama.jpg").exists()
    saved = json.loads((result.folder / "result.json").read_text())
    assert saved["ok"] and saved["method"] == "features"


def test_a_featureless_scene_falls_back_to_the_angles(tmp_path):
    frames, angles = PanScene.frames(PanScene.scene(textured=False))
    result = PanoramaStitcher(ABEX).stitch(frames, angles, attempt(tmp_path))
    assert result.ok and result.method == "angles" and result.aspect >= 3.0


def test_a_featureless_scene_without_angles_fails_cleanly(tmp_path):
    frames, _ = PanScene.frames(PanScene.scene(textured=False))
    result = PanoramaStitcher(ABEX).stitch(frames, None, attempt(tmp_path))
    assert not result.ok and result.image is None and result.method == "failed"
    assert result.message == "Feature stitching failed and no pan angles were given"
    assert not (result.folder / "panorama.jpg").exists()
    assert (result.folder / "result.json").exists()


def test_the_fallback_needs_one_angle_per_frame(tmp_path):
    frames, angles = PanScene.frames(PanScene.scene(textured=False))
    with pytest.raises(ValueError, match="one angle per frame"):
        PanoramaStitcher(ABEX).stitch(frames, angles[:3], attempt(tmp_path))


def test_each_attempt_keeps_its_frames_in_its_own_folder(tmp_path):
    frames, angles = PanScene.frames(PanScene.scene(textured=False))
    first = PanoramaStitcher(ABEX).stitch(frames, angles, attempt(tmp_path))
    second = PanoramaStitcher(ABEX).stitch(frames[:3], angles[:3], attempt(tmp_path))
    assert first.folder != second.folder
    assert len(list(second.folder.glob("frame_*.jpg"))) == 3
    assert (second.folder / f"frame_01_{angles[1]:+07.1f}deg.jpg").exists()


def test_fewer_than_two_frames_fail(tmp_path):
    frames, _ = PanScene.frames(PanScene.scene())
    result = PanoramaStitcher(ABEX).stitch(frames[:1], None, attempt(tmp_path))
    assert not result.ok and result.method == "failed"
    assert result.message == "Need at least 2 overlapping frames"
    assert (result.folder / "frame_00.jpg").exists()


def test_a_stop_before_saving_leaves_no_panorama(tmp_path):
    frames, angles = PanScene.frames(PanScene.scene(textured=False))
    result = PanoramaStitcher(ABEX).stitch(
        frames, angles, attempt(tmp_path), before_save=lambda: False
    )
    assert not result.ok and result.message == "canceled"
    assert not (result.folder / "panorama.jpg").exists()
