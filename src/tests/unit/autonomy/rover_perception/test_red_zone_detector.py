"""The red zone detector on synthetic soil: red found, clean soil left alone, settings checked."""

import dataclasses
from pathlib import Path

import cv2
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from rover_perception.red_zone.calibration_pass import CalibrationPass
from rover_perception.red_zone.detector_settings import (
    CalibrationSettings,
    DetectorSettings,
    PointSettings,
    SettingsReader,
)
from rover_perception.red_zone.red_zone_detector import NotCalibrated, RedZoneDetector
from rover_perception.red_zone.soil_features import SoilFeatures
from rover_perception.red_zone.zone_overlay import ZoneOverlay
from rover_perception.red_zone.zone_points import Intrinsics, ZonePoints
from rover_test_utils import yaml_parameters

pytestmark = pytest.mark.unit

PARAMS = Path(get_package_share_directory("rover_perception")) / "config" / "red_zone.yaml"
H, W = 480, 640
FPS = 30.0


def file_values():
    return yaml_parameters(PARAMS, "red_zone")


def settings(kind, prefix, **changes):
    values = file_values()
    values.update({f"{prefix}.{k}": v for k, v in changes.items()})
    return SettingsReader(values.__getitem__).fill(kind, prefix)


class Terrain:
    """Brown sandy soil with grain, a new grain pattern per frame like a moving camera."""

    def __init__(self, seed=0):
        self._rng = np.random.default_rng(seed)

    def soil(self):
        base = np.empty((H, W, 3), np.float32)
        base[:] = (70, 110, 150)  # BGR, a light brown
        base += self._rng.normal(0, 12, (H, W, 1))  # brightness grain
        base += self._rng.normal(0, 4, (H, W, 3))  # colour grain
        return np.clip(base, 0, 255).astype(np.uint8)

    def with_red(self, centre, radius):
        frame = self.soil()
        cv2.circle(frame, centre, radius, (30, 30, 200), -1)
        return frame


def calibrated(**changes):
    detector = RedZoneDetector(settings(DetectorSettings, "detector", **changes))
    terrain = Terrain()
    detector.calibrate([terrain.soil() for _ in range(5)], "roi", 3000)
    return detector, terrain


def run(detector, frames, start=0):
    result = None
    for i, frame in enumerate(frames, start):
        result = detector.process(frame, i / FPS)
    return result


def cells_at(result, centre):
    """(row, col) of the grid cell that holds an image point of the full-size frame."""
    scale = result.image_shape[1] / W
    x, y = centre[0] * scale, centre[1] * scale
    return int((y - result.grid.y0) // result.grid.patch), int(x // result.grid.patch)


def test_the_parameter_file_fills_every_setting_and_nothing_else():
    values = file_values()
    expected = {"process_rate"}
    for kind, prefix in (
        (DetectorSettings, "detector"),
        (CalibrationSettings, "calibration"),
        (PointSettings, "points"),
    ):
        expected |= {f"{prefix}.{f.name}" for f in dataclasses.fields(kind)}
        settings(kind, prefix)  # valid as written
    qos = {k for k in values if k.startswith("qos.")}
    assert set(values) - qos == expected


def test_a_red_object_on_the_ground_is_confirmed():
    detector, terrain = calibrated()
    centre = (320, 360)
    result = run(detector, [terrain.with_red(centre, 40) for _ in range(3)])
    assert result.found
    row, col = cells_at(result, centre)
    assert result.confirmed[row, col]
    # nothing far from the object
    ys, xs = np.nonzero(result.confirmed)
    patch = result.grid.patch
    assert np.all(np.abs(xs * patch + patch / 2 - centre[0]) < 40 + 2 * patch)


def test_clean_soil_gives_no_red_zone():
    detector, terrain = calibrated()
    results = [detector.process(terrain.soil(), i / FPS) for i in range(90)]
    assert not any(r.found for r in results)
    assert any(r.refit for r in results), "the strip is learned from while driving on soil"


def test_a_small_far_object_is_caught_by_the_pixel_path():
    detector, terrain = calibrated()
    centre = (500, 300)
    result = run(detector, [terrain.with_red(centre, 9) for _ in range(3)])
    row, col = cells_at(result, centre)
    assert result.frac_path[row, col]
    assert result.found


def test_red_in_the_sky_is_not_scored():
    detector, terrain = calibrated()
    result = run(detector, [terrain.with_red((320, 60), 40) for _ in range(3)])
    assert not result.found


def test_a_red_object_in_the_strip_is_never_learned_as_soil():
    detector, terrain = calibrated(update_every_s=0.1)
    centre = (320, 450)  # inside the strip ahead of the wheels
    results = [detector.process(terrain.with_red(centre, 30), i / FPS) for i in range(60)]
    assert sum(r.refit for r in results) > 3
    assert results[-1].confirmed[cells_at(results[-1], centre)]


def test_a_stray_red_spot_in_the_calibration_is_trimmed():
    detector = RedZoneDetector(settings(DetectorSettings, "detector"))
    terrain = Terrain()
    frames = [terrain.soil() for _ in range(4)] + [terrain.with_red((100, 400), 8)]
    detector.calibrate(frames, "roi", 3000)
    centre = (320, 360)
    assert run(detector, [terrain.with_red(centre, 40) for _ in range(3)]).found


def test_calibration_on_the_strip_alone():
    detector = RedZoneDetector(settings(DetectorSettings, "detector"))
    terrain = Terrain()
    detector.calibrate([terrain.soil() for _ in range(5)], "strip", 3000)
    assert run(detector, [terrain.with_red((320, 360), 40) for _ in range(3)]).found


def test_frames_are_resized_to_the_work_width():
    detector, terrain = calibrated()
    big = cv2.resize(terrain.with_red((320, 360), 40), (2 * W, 2 * H))
    result = run(detector, [big] * 3)
    assert result.image_shape == (H, W)
    assert result.found


def test_processing_before_a_calibration_is_refused():
    detector = RedZoneDetector(settings(DetectorSettings, "detector"))
    assert not detector.calibrated
    with pytest.raises(NotCalibrated):
        detector.process(Terrain().soil(), 0.0)
    with pytest.raises(ValueError, match="no calibration frames"):
        detector.calibrate([], "roi", 3000)


def test_with_self_update_off_the_model_never_changes():
    detector, terrain = calibrated(self_update=False)
    results = [detector.process(terrain.soil(), i / FPS) for i in range(90)]
    assert not any(r.refit for r in results)
    assert detector.memory.refits == 0
    assert "update" not in results[-1].ms


@pytest.mark.parametrize(
    "change, message",
    [
        ({"roi_top": 1.5}, "roi_top must be from 0 to 1"),
        ({"patch": 0}, "patch must be above 0"),
        ({"z_a": float("nan")}, "z_a must be finite"),
        ({"gmm_features": ["a", "red"]}, "unknown"),
        ({"gmm_features": []}, "at least one feature"),
        ({"strip_x0": 0.8}, "strip_x0 must be left of"),
        ({"tau_percentile": 0.0}, "tau_percentile"),
        ({"anchor_min_frac": 1.0}, "anchor_min_frac must be below 1"),
        ({"ema_alpha": 0.0}, "ema_alpha must be above 0"),
        ({"self_update": 1}, "must be true or false"),
        ({"work_width": "640"}, "must be a number"),
        ({"work_width": 640.5}, "must be a whole number"),
        ({"min_cells": True}, "must be a number"),
    ],
)
def test_a_bad_detector_value_is_refused_by_name(change, message):
    with pytest.raises(ValueError, match=message):
        settings(DetectorSettings, "detector", **change)


@pytest.mark.parametrize(
    "kind, prefix, change, message",
    [
        (CalibrationSettings, "calibration", {"region": "sky"}, "region must be one of"),
        (CalibrationSettings, "calibration", {"frames": 0}, "frames must be above 0"),
        (PointSettings, "points", {"min_depth": 20.0}, "min_depth"),
        (PointSettings, "points", {"samples_per_side": 0}, "samples_per_side"),
        (PointSettings, "points", {"depth_max_age": -1.0}, "depth_max_age"),
        (PointSettings, "points", {"millimetres": 0.0}, "millimetres"),
    ],
)
def test_a_bad_calibration_or_point_value_is_refused_by_name(kind, prefix, change, message):
    with pytest.raises(ValueError, match=message):
        settings(kind, prefix, **change)


def test_a_calibration_pass_takes_one_frame_of_every_few():
    calibration = CalibrationPass(settings(CalibrationSettings, "calibration", frames=3, every=2))
    assert calibration.offer("ignored") is None
    calibration.start()
    taken = [calibration.offer(i) for i in range(5)]
    assert taken == [None, None, None, None, [0, 2, 4]]
    assert not calibration.collecting
    calibration.start()
    calibration.offer(0)
    calibration.start()  # starts over
    assert [calibration.offer(i) for i in range(5)][-1] == [0, 2, 4]


class TestZonePoints:
    INTRINSICS = Intrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=W, height=H)

    def result(self):
        detector, terrain = calibrated()
        return run(detector, [terrain.with_red((320, 360), 40) for _ in range(3)])

    def test_the_intrinsics_come_from_k(self):
        k = [500.0, 0.0, 320.0, 0.0, 510.0, 240.0, 0.0, 0.0, 1.0]
        assert Intrinsics.from_k(k, W, H) == Intrinsics(500.0, 510.0, 320.0, 240.0, W, H)
        assert not Intrinsics.from_k([0.0] * 9, W, H).valid

    def test_flat_depth_gives_points_under_the_object(self):
        result = self.result()
        depth = np.full((H, W), 2.0, np.float32)
        points = ZonePoints(settings(PointSettings, "points")).of(result, self.INTRINSICS, depth)
        per_cell = settings(PointSettings, "points").samples_per_side ** 2
        assert points.shape == (int(result.confirmed.sum()) * per_cell, 3)
        assert points.dtype == np.float32
        assert np.all(points[:, 2] == 2.0)
        # the object is at u 320, v 360: centred in x, below the centre in y
        x, y = points[:, 0].mean(), points[:, 1].mean()
        assert x == pytest.approx(0.0, abs=0.05)
        assert y == pytest.approx((360 - 240) * 2.0 / 500.0, abs=0.05)

    def test_unknown_or_out_of_range_depth_gives_no_point(self):
        result = self.result()
        zone = ZonePoints(settings(PointSettings, "points"))
        for value in (np.nan, 0.1, 50.0):
            depth = np.full((H, W), value, np.float32)
            assert zone.of(result, self.INTRINSICS, depth).shape == (0, 3)

    def test_a_smaller_depth_image_covers_the_same_view(self):
        result = self.result()
        zone = ZonePoints(settings(PointSettings, "points"))
        full = zone.of(result, self.INTRINSICS, np.full((H, W), 2.0, np.float32))
        half = zone.of(result, self.INTRINSICS, np.full((H // 2, W // 2), 2.0, np.float32))
        np.testing.assert_allclose(full, half)

    def test_a_larger_colour_image_scales_the_cells(self):
        result = self.result()
        big = Intrinsics(fx=1000.0, fy=1000.0, cx=640.0, cy=480.0, width=2 * W, height=2 * H)
        zone = ZonePoints(settings(PointSettings, "points"))
        u, v = zone.pixels(result, big)
        assert np.mean(u) == pytest.approx(640.0, abs=40)
        assert np.mean(v) == pytest.approx(720.0, abs=40)

    def test_no_confirmed_cell_gives_no_point(self):
        detector, terrain = calibrated()
        result = run(detector, [terrain.soil()])
        depth = np.full((H, W), 2.0, np.float32)
        points = ZonePoints(settings(PointSettings, "points")).of(result, self.INTRINSICS, depth)
        assert points.shape == (0, 3)


def test_the_overlay_marks_the_confirmed_cells():
    detector, terrain = calibrated()
    frame = terrain.with_red((320, 360), 40)
    result = run(detector, [frame] * 3)
    s = detector.settings
    image = ZoneOverlay(s, SoilFeatures(s).resize).draw(frame, result, label="test")
    assert image.shape == (H, W, 3)
    assert not np.array_equal(image, frame)
    row, col = cells_at(result, (320, 360))
    p = result.grid.patch
    cell = image[result.grid.y0 + row * p : result.grid.y0 + (row + 1) * p, col * p : (col + 1) * p]
    blue, green, red = cell.reshape(-1, 3).mean(axis=0)
    assert red > 2 * green and red > 2 * blue
