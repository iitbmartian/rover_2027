"""The steering gains that protect the real rover: the shipped base values are stable on the real
chain, and real_drive.yaml pins its own values and overrides only keys that loops.yaml has."""

import pytest
import yaml
from rover_configs import ConfigFiles

pytestmark = pytest.mark.unit
FEEDBACK_DELAY = 0.1  # s, the real chain (20 Hz wheel data), docs/hardware/drive_parameters.md
STEER_SPEED = 1.63  # rad/s of the steering axis at duty 1
DELAY_RULE = (
    0.45  # kp x steering speed x delay stays at or below about 0.4 (2.5 x 1.63 x 0.1 = 0.41)
)
REAL_STEER = {"kp": 2.5, "ki": 0.8, "kd": 0.05, "deadzone": 0.0873}
REAL_DRIVE = {"kp": 0.05, "ki": 0.3, "ks": 0.0}


def block(relative, node):
    path = ConfigFiles().path(relative)
    return yaml.safe_load(path.read_text(encoding="utf-8"))[node]["ros__parameters"]


def base():
    return block("mobility/nodes/loops.yaml", "wheel_controller")


def real():
    return block("mobility/targets/real_drive.yaml", "wheel_controller")


def test_the_real_target_pins_its_steering_and_drive_gains():
    for group, wanted in (("steer", REAL_STEER), ("drive", REAL_DRIVE)):
        assert real()[group] == pytest.approx(wanted), group


def test_the_real_steering_deadzone_is_five_degrees():
    assert real()["steer"]["deadzone"] == pytest.approx(0.0873, abs=1e-4)


def test_the_real_target_overrides_only_keys_that_loops_yaml_has():
    for key, value in real().items():
        if key in ("autotune",) or not isinstance(value, dict):
            continue
        assert key in base(), f"real_drive.yaml sets {key}, which loops.yaml does not have"
        assert set(value) <= set(base()[key]), f"{key}: {set(value) - set(base()[key])}"
    assert set(real()) - {"feedback_timeout", "steer", "drive"} == set()


def test_the_shipped_steering_gains_are_stable_on_the_real_chain():
    steer = base()["steer"]
    assert steer["kp"] * STEER_SPEED * FEEDBACK_DELAY <= DELAY_RULE
    assert steer["kp"] <= 3.0


def test_the_shipped_steering_gains_equal_the_real_ones():
    for key in ("kp", "ki", "kd"):
        assert base()["steer"][key] == real()["steer"][key]


def test_no_real_target_file_runs_unstable_steering_gains():
    """A new real target file must carry the steering override or the base gains must be stable."""
    base_steer = base()["steer"]["kp"]
    for path in ConfigFiles().path("mobility/targets/real_drive.yaml").parent.glob("real_*.yaml"):
        wheel = yaml.safe_load(path.read_text(encoding="utf-8")).get("wheel_controller")
        if wheel is None:
            continue
        kp = ((wheel.get("ros__parameters") or {}).get("steer") or {}).get("kp", base_steer)
        assert kp <= 3.0, path.name
