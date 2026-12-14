"""The dynamic mode around the eight loops: unchanged without parts, observers, the park
supervisor, and its settings file."""

import math
import random

import pytest
import yaml
from dynamic_cases import GUARD, MOTOR, OBSERVER, JointPlant, replaced
from rover_configs import ConfigFiles
from rover_drive_control.dynamic.dynamic_loops import DynamicLoops
from rover_drive_control.dynamic.dynamic_settings import DynamicSettings
from rover_drive_control.dynamic.load.disturbance_observer import DisturbanceObserver
from rover_drive_control.dynamic.safety.cbf_filter import CbfFilter
from rover_drive_control.dynamic.safety.driven_path import DrivenPath
from rover_drive_control.dynamic.safety.park_supervisor import ParkSettings, ParkSupervisor
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains

pytestmark = pytest.mark.unit
WHEELS = ("fl", "fr", "bl", "br")
STEER = PidGains(kp=3.0, ki=0.5, kd=0.05, kr=0.15, i_limit=0.4, deadzone=0.002)
DRIVE = PidGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
PARK = ParkSettings(
    retrace=True,
    speed=0.67,
    on_ground=0.8,
    t_ground=1.0,
    max_travel=13.3,
    max_time=20.0,
    quiet_time=0.5,
)


def test_without_parts_the_loops_are_the_plain_controller():
    plain = WheelController(WHEELS, STEER, DRIVE, steer_release=0.035)
    dyn = DynamicLoops(WheelController(WHEELS, STEER, DRIVE, steer_release=0.035), WHEELS)
    rng = random.Random(4)
    for k in range(2000):
        sp = {f"{w}_steer": 0.5 * math.sin(0.01 * k + i) for i, w in enumerate(WHEELS)}
        sp.update({f"{w}_drive": 3.0 * math.sin(0.003 * k) for w in WHEELS})
        pos = {f"{w}_steer": rng.gauss(0.0, 0.3) for w in WHEELS}
        vel = {f"{w}_drive": rng.gauss(0.0, 2.0) for w in WHEELS}
        a = plain.update(sp, pos, vel, 0.01)
        b = dyn.update(sp, pos, vel, 0.01)
        assert a == b


def test_the_common_drive_observer_gives_every_drive_the_same_duty():
    obs = DisturbanceObserver(replaced(OBSERVER, tau=0.1), 1, False)
    dyn = DynamicLoops(
        WheelController(("fl", "fr"), PidGains(kp=1.0), PidGains(kp=0.1, kv=0.1)),
        ("fl", "fr"),
        drive_observer=obs,
    )
    sp = {"fl_steer": 0.0, "fr_steer": 0.0, "fl_drive": 2.0, "fr_drive": 2.0}
    for _ in range(50):
        dyn.update(sp, {"fl_steer": 0.0, "fr_steer": 0.0}, {"fl_drive": 1.0, "fr_drive": 1.0}, 0.01)
    assert dyn.observed["fl_drive"] == dyn.observed["fr_drive"] != 0.0


def test_the_observer_leaves_a_known_slope_load_to_the_slope_term_and_freezes_parked():
    tau, k = 0.11, 12.0
    b = k / tau
    obs = DisturbanceObserver(replaced(OBSERVER, b0=b, tau=tau, wo=10.0), 1, False)
    drive = PidGains(kp=0.1, ki=0.15, kv=1 / k, i_limit=0.4)
    dyn = DynamicLoops(
        WheelController(("fl",), PidGains(kp=1.0), drive), ("fl",), drive_observer=obs
    )
    w, d = 0.0, 30.0
    for step in range(800):
        sp = 3.0 if step < 600 else 0.0
        u = dyn.update(
            {"fl_steer": 0.0, "fl_drive": sp},
            {"fl_steer": 0.0},
            {"fl_drive": w},
            0.01,
            slope={"fl_drive": d / b},  # a perfect slope term
        )
        w += 0.01 * (-w / tau + b * u["fl_drive"] - d)
        if step == 590:
            assert abs(dyn.observed["fl_drive"]) < 0.02  # nothing left to cancel
            assert abs(w - 3.0) < 0.05
        if step == 650:
            held = dyn.observed["fl_drive"]
    assert dyn.observed["fl_drive"] == held


def test_the_steering_observer_holds_parked_on_target():
    s = replaced(OBSERVER, b0=450.0, tau=0.016, wo=20.0, hold_band=0.007, hold_cap=0.0)
    loops = WheelController(("fl",), PidGains(kp=3.0, deadzone=0.007), PidGains(kp=0.1))
    dyn = DynamicLoops(loops, ("fl",), observers={"fl_steer": DisturbanceObserver(s, 2, True)})
    vel = {"fl_drive": 0.0, "fl_steer": 0.0}
    for _ in range(20):
        dyn.update({"fl_steer": 0.3, "fl_drive": 0.0}, {"fl_steer": 0.2}, vel, 0.01)
    assert dyn.observed["fl_steer"] != 0.0
    for _ in range(100):
        dyn.update({"fl_steer": 0.3, "fl_drive": 0.0}, {"fl_steer": 0.297}, vel, 0.01)
    assert dyn.observed["fl_steer"] == 0.0


def park_run(up=True, retrace=True, seconds=120.0):
    """One drive wheel: flat for x < 0.5 m, 30 deg beyond. Drive 2.5 m, up or down, then park."""
    inertia = 0.3 + 107.5 / 4 * 0.15**2
    plant = JointPlant(inertia)
    b0 = 0.03 * 50 * 24.0 / (0.5 * inertia)
    a = (0.03 * 0.03 * 2500 / 0.5 + 0.5) / inertia
    guard = CbfFilter({"fl_drive": MOTOR}, {"fl_drive": replaced(GUARD, b0=b0, a=a)})
    park = ParkSupervisor(("fl",), replaced(PARK, retrace=retrace))
    dyn = DynamicLoops(
        WheelController(("fl",), PidGains(kp=3.0), DRIVE), ("fl",), guard=guard, park=park
    )
    x = 0.0 if up else 4.0
    v = 2.0 if up else -2.0
    out = dict(x_min=x, x_max=x, events=[], states=set())
    for k in range(int(seconds / 0.01)):
        sp = v if k * 0.01 < 2.5 / 0.3 else 0.0
        u = dyn.update(
            {"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0}, {"fl_drive": plant.vel}, 0.01
        )["fl_drive"]
        load = 0.0 if x < 0.5 else 107.5 / 4 * 9.80665 * 0.15 * 0.5
        x0 = plant.pos
        for _ in range(10):
            plant.step(u, 0.001, load_torque=-load)
        x += (plant.pos - x0) * 0.15
        out["x_min"], out["x_max"] = min(out["x_min"], x), max(out["x_max"], x)
        out["events"] += park.events
        park.events = []
        if park.alarm is not None:
            out["states"].add(park.alarm["state"])
    out["x_end"], out["alarm"] = x, park.alarm
    return out


def test_an_overheating_parked_hold_alarms_and_retraces_to_flat_ground():
    r = park_run()
    assert "parked_hot" in [kind for kind, _ in r["events"]]
    assert "retreat" in r["states"]
    assert 0.0 <= r["x_end"] < 0.7  # back on the flat
    assert r["alarm"] is not None and r["alarm"]["state"] == "hold"  # until the operator acts


def test_after_driving_down_the_parked_alarm_never_climbs():
    r = park_run(up=False)
    assert "parked_hot" in [kind for kind, _ in r["events"]]
    assert "retreat" not in r["states"] and r["x_max"] <= 4.0 + 1e-6
    assert any("uphill" in m for kind, m in r["events"] if kind == "parked_hot")


def test_with_retrace_off_the_parked_alarm_only_alarms():
    r = park_run(retrace=False)
    assert any(kind == "parked_hot" for kind, _ in r["events"])
    assert "retreat" not in r["states"] and r["x_end"] > 2.0


def test_the_driven_path_is_net_and_starts_again_with_each_command():
    path, drives, move_min = DrivenPath(), ["fl_drive"], {"fl_drive": 0.2}
    for _ in range(100):  # 1 s forward at 2 rad/s
        path.track({"fl_drive": 2.0}, {"fl_drive": 2.0}, drives, move_min, 0.01)
    assert abs(path.driven - 2.0) < 1e-6
    for _ in range(50):  # rolled back 0.5 s at 1 rad/s under the same command
        path.track({"fl_drive": 2.0}, {"fl_drive": -1.0}, drives, move_min, 0.01)
    assert abs(path.driven - 1.5) < 1e-6
    path.track({"fl_drive": 0.0}, {"fl_drive": 0.0}, drives, move_min, 0.01)
    assert path.driven == 0.0


def rover_values():
    path = ConfigFiles().path("mobility/nodes/dynamic.yaml")
    with open(path, encoding="utf-8") as file:
        params = yaml.safe_load(file)["wheel_controller"]["ros__parameters"]
    flat = {}

    def walk(prefix, value):
        if isinstance(value, dict):
            for k, v in value.items():
                walk(f"{prefix}.{k}" if prefix else k, v)
        else:
            flat[prefix] = value

    walk("", params)
    return flat


def test_dynamic_yaml_holds_every_setting_and_no_other_key():
    assert sorted(rover_values()) == sorted(DynamicSettings.names())


def test_the_rover_values_load_without_problems():
    values = rover_values()
    settings = DynamicSettings.read(values.__getitem__, wheel_radius=0.15)
    assert settings.problems() == []
    assert abs(settings.park.speed - 0.1 / 0.15) < 1e-12  # m/s became wheel rad/s


@pytest.mark.parametrize("key", ["guard.drive.i_cont", "slip.on_time", "observer.steer.b0"])
@pytest.mark.parametrize("bad", [-1.0, math.nan])
def test_a_bad_value_is_named(key, bad):
    values = dict(rover_values(), **{key: bad})
    problems = DynamicSettings.read(values.__getitem__, wheel_radius=0.15).problems()
    assert any(p.startswith(key) for p in problems)


def test_an_observer_scales_the_ki_of_its_loop_only():
    gains = PidGains(kp=1.0, ki=2.0)
    assert DynamicSettings.scaled(gains, True, 0.25).ki == 0.5
    assert DynamicSettings.scaled(gains, False, 0.25) is gains


def test_the_guard_reset_keeps_the_heat_and_clears_the_rest():
    guard = CbfFilter({"fl_drive": MOTOR}, {"fl_drive": replaced(GUARD)})
    joint = guard.j["fl_drive"]
    joint.heat, joint.state, joint.t_bad = 0.7, "overload", 1.5
    guard.reset()
    fresh = guard.j["fl_drive"]
    assert (fresh.heat, fresh.state, fresh.t_bad) == (0.7, "ok", 0.0)
