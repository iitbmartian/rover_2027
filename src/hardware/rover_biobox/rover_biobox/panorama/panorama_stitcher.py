"""Stitches the photos of a panorama into one wide image, and saves the attempt.

From ABex abex_base (abex/panorama.py and the atomic writes of abex/fsutil.py), same behaviour:
cv2.Stitcher feature matching on frames scaled down to max_width; when matching fails and the pan
angles are known, the frames are placed by angle instead (common on featureless terrain); the
height is cropped (centred) to reach 1:min_aspect; the black border crop is dropped when it would
keep less than half of the image. Every file is written to a temporary name and renamed into
place, so a reader never sees half a file.
"""

import json
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

CANCELED = "canceled"


@dataclass(frozen=True)
class PanoramaSettings:
    """hfov_deg: deg, the camera's horizontal field of view. max_width: px, frames wider are
    scaled down. min_aspect: the panorama is at least min_aspect times wider than high."""

    hfov_deg: float
    max_width: int
    min_aspect: float


@dataclass(frozen=True)
class PanoramaResult:
    """method: "features", "angles" or "failed". aspect: width / height of image, 0.0 without one.
    folder: the attempt folder the frames and the result were saved in."""

    ok: bool
    image: np.ndarray | None
    method: str
    aspect: float
    message: str
    folder: Path | None = None

    def meta(self):
        """The fields of result.json."""
        return {
            "ok": self.ok,
            "method": self.method,
            "aspect": round(self.aspect, 3),
            "message": self.message,
            "attempt_dir": str(self.folder) if self.folder else None,
            "size": list(self.image.shape[1::-1]) if self.image is not None else None,
        }


class _AtomicFile:
    """Writes a file to a temporary name in its folder, then renames it into place."""

    @staticmethod
    def write_bytes(path, data):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
        try:
            with os.fdopen(fd, "wb") as file:
                file.write(data)
                file.flush()
                os.fsync(file.fileno())
            os.replace(tmp, path)
        except BaseException:
            Path(tmp).unlink(missing_ok=True)
            raise
        return path

    @staticmethod
    def write_json(path, value):
        text = json.dumps(value, indent=2) + "\n"
        return _AtomicFile.write_bytes(path, text.encode("utf-8"))

    @staticmethod
    def write_image(path, image, jpeg_quality=95):
        path = Path(path)
        ext = path.suffix.lower()
        params = [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality] if ext in (".jpg", ".jpeg") else []
        ok, buffer = cv2.imencode(ext, image, params)
        if not ok:
            raise ValueError(f"Could not encode image for {path}")
        return _AtomicFile.write_bytes(path, buffer.tobytes())


def crop_black_borders(stitched, min_keep=0.5):
    """The largest inner rectangle without black stitching borders. Falls back to the bounding box
    when trimming would keep less than min_keep of its area."""
    gray = cv2.cvtColor(stitched, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, 1, 255, cv2.THRESH_BINARY)
    thresh = cv2.erode(thresh, np.ones((5, 5), np.uint8), iterations=2)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return stitched
    bx, by, bw, bh = cv2.boundingRect(max(contours, key=cv2.contourArea))
    x, y, w, h = _trim_to_filled(thresh, bx, by, bw, bh)
    if w * h < min_keep * bw * bh:
        return stitched[by : by + bh, bx : bx + bw]
    return stitched[y : y + h, x : x + w]


def _trim_to_filled(thresh, x, y, w, h):
    """Shrink the rectangle 2 px a side until each edge is over 98 % filled."""
    mask = thresh[y : y + h, x : x + w]
    while h > 20 and w > 20:
        top, bottom = np.mean(mask[0, :] > 0) > 0.98, np.mean(mask[-1, :] > 0) > 0.98
        left, right = np.mean(mask[:, 0] > 0) > 0.98, np.mean(mask[:, -1] > 0) > 0.98
        if top and bottom and left and right:
            break
        if not top:
            y, h = y + 2, h - 2
        if not bottom:
            h -= 2
        if not left:
            x, w = x + 2, w - 2
        if not right:
            w -= 2
        mask = thresh[y : y + h, x : x + w]
    return x, y, w, h


def enforce_aspect(image, min_aspect):
    """Crop the height (centred) so width / height >= min_aspect. The width never shrinks."""
    h, w = image.shape[:2]
    if w / h >= min_aspect:
        return image
    new_h = max(1, int(w / min_aspect))
    top = (h - new_h) // 2
    return image[top : top + new_h]


def stitch_by_features(frames):
    """cv2.Stitcher in panorama mode, border cropped, or None when matching fails."""
    stitcher = cv2.Stitcher_create(cv2.Stitcher_PANORAMA)
    try:
        status, panorama = stitcher.stitch(frames)
    except cv2.error:
        return None
    if status != cv2.Stitcher_OK or panorama is None or panorama.size == 0:
        return None
    return crop_black_borders(panorama)


def stitch_by_angles(frames, angles_deg, hfov_deg):
    """Place the frames on a canvas by their pan angle (deg, increasing to the right), blended
    linearly where they overlap. Assumes a level camera turning about a vertical axis."""
    if len(frames) != len(angles_deg):
        raise ValueError("Need one angle per frame")
    h = min(f.shape[0] for f in frames)
    order = np.argsort(angles_deg)
    frames = [frames[i][:h] for i in order]
    angles = [float(angles_deg[i]) for i in order]
    px_per_deg = frames[0].shape[1] / hfov_deg
    offsets = [int(round((a - angles[0]) * px_per_deg)) for a in angles]
    width = offsets[-1] + frames[-1].shape[1]
    total = np.zeros((h, width, 3), np.float32)
    weight = np.zeros((h, width, 1), np.float32)
    for frame, x0 in zip(frames, offsets, strict=True):
        fw = frame.shape[1]
        # triangle weights: the centre of each frame wins, its edges fade into the neighbours
        ramp = 1.0 - np.abs(np.linspace(-1.0, 1.0, fw, dtype=np.float32))
        weights = np.maximum(ramp, 1e-3)[None, :, None]
        total[:, x0 : x0 + fw] += frame.astype(np.float32) * weights
        weight[:, x0 : x0 + fw] += weights
    covered = weight[..., 0] > 0
    out = np.zeros((h, width, 3), np.uint8)
    out[covered] = np.clip(total[covered] / weight[covered], 0, 255).astype(np.uint8)
    return out


class PanoramaStitcher:
    """Stitches one attempt and saves it in its folder.

    Example:
        stitcher = PanoramaStitcher(PanoramaSettings(hfov_deg=60.0, max_width=1280, min_aspect=3.0))
        result = stitcher.stitch(frames, [0.0, 30.0], StampedFolder.create(root, "attempt"))
    """

    def __init__(self, settings: PanoramaSettings):
        self._settings = settings

    def stitch(self, frames, angles_deg, folder, before_save=None):
        """Stitch BGR frames and save frame_XX[_+angle deg].jpg, panorama.jpg and result.json in
        folder. angles_deg: deg, one per frame, or None. before_save() is called before the
        panorama is saved; when it returns False nothing more is saved and the result is
        "canceled". Raises ValueError when the angle fallback runs without one angle per frame."""
        folder = Path(folder)
        self._save_frames(frames, angles_deg, folder)
        result = self._compose(frames, angles_deg)
        if before_save is not None and not before_save():
            return PanoramaResult(False, None, "failed", 0.0, CANCELED, folder)
        return self._save_result(result, folder)

    def _compose(self, frames, angles_deg):
        if len(frames) < 2:
            return self._result(False, None, "failed", "Need at least 2 overlapping frames")
        scaled = self._scale(frames)
        panorama = stitch_by_features(scaled)
        method, message = "features", "stitched by feature matching"
        if panorama is None:
            if angles_deg is None:
                text = "Feature stitching failed and no pan angles were given"
                return self._result(False, None, "failed", text)
            panorama = stitch_by_angles(scaled, angles_deg, self._settings.hfov_deg)
            method, message = "angles", "feature matching failed; frames placed by known pan angles"
        return self._cropped(panorama, method, message)

    def _cropped(self, panorama, method, message):
        min_aspect = self._settings.min_aspect
        before = panorama.shape[1] / panorama.shape[0]
        panorama = enforce_aspect(panorama, min_aspect)
        if panorama.shape[1] / panorama.shape[0] > before + 1e-6:
            message += f"; height cropped to reach 1:{min_aspect:g} (was 1:{before:.2f})"
        return self._result(True, panorama, method, message)

    @staticmethod
    def _result(ok, image, method, message):
        aspect = image.shape[1] / image.shape[0] if image is not None else 0.0
        return PanoramaResult(ok, image, method, aspect, message)

    def _scale(self, frames):
        max_width = self._settings.max_width
        return [
            cv2.resize(
                f,
                (max_width, int(f.shape[0] * max_width / f.shape[1])),
                interpolation=cv2.INTER_AREA,
            )
            if f.shape[1] > max_width
            else f
            for f in frames
        ]

    @staticmethod
    def _save_frames(frames, angles_deg, folder):
        for i, frame in enumerate(frames):
            has_angle = angles_deg is not None and i < len(angles_deg)
            tag = f"_{angles_deg[i]:+07.1f}deg" if has_angle else ""
            _AtomicFile.write_image(folder / f"frame_{i:02d}{tag}.jpg", frame)

    @staticmethod
    def _save_result(result, folder):
        saved = PanoramaResult(
            result.ok, result.image, result.method, result.aspect, result.message, folder
        )
        if saved.image is not None:
            _AtomicFile.write_image(folder / "panorama.jpg", saved.image)
        _AtomicFile.write_json(folder / "result.json", saved.meta())
        return saved
