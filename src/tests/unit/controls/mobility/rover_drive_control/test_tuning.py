"""The auto tuner's logic: programs, the fit, SIMC, the gate, the wheel consistency, the judgement
of the verification move, and its settings file."""

import dataclasses
import math

import numpy as np
import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.pid.pid_gains import PidGains
from rover_drive_control.tuning.checks.closed_loop import ClosedLoop
from rover_drive_control.tuning.checks.loop_margins import LoopMargins
from rover_drive_control.tuning.gate.gain_gate import GainGate
from rover_drive_control.tuning.gate.loop_tuner import LoopTuner, TuneResult
from rover_drive_control.tuning.gate.observer_gate import ObserverGateSettings
from rover_drive_control.tuning.gate.simc_rules import SimcRules
from rover_drive_control.tuning.gate.tune_settings import ExcitationSettings, TuneSettings
from rover_drive_control.tuning.model.excitation import Excitation
from rover_drive_control.tuning.model.plant_model import PlantModel
from rover_drive_control.tuning.model.slope_gain import SlopeGain
from rover_drive_control.tuning.model.system_id import SystemId
from rover_drive_control.tuning.run.controller_gains import ControllerGains
from rover_drive_control.tuning.run.sample_log import SampleLog
from rover_drive_control.tuning.run.verify_judge import VerifyJudge

pytestmark = pytest.mark.unit


def values():
    path = ConfigFiles().path("mobility/nodes/autotune.yaml")
    params = yaml.safe_load(path.read_text())["autotune"]["ros__parameters"]
    flat = {}

    def walk(prefix, v):
        if isinstance(v, dict) and not prefix.endswith("bounds"):
            for k, x in v.items():
                walk(f"{prefix}.{k}" if prefix else k, x)
        elif isinstance(v, dict):
            for k, x in v.items():
                flat[f"{prefix}.{k}"] = x
        else:
            flat[prefix] = v

    walk("", params)
    return flat


VALUES = values()
DRIVE = TuneSettings.read(VALUES.__getitem__, "drive")
STEER = TuneSettings.read(VALUES.__getitem__, "steer")
BASE_DRIVE = PidGains(kp=0.3, ki=1.0, kv=0.19, ks=0.016, i_limit=0.5, hold_i_limit=0.3)


def drive_model(**k):
    return PlantModel("fopdt", **{**dict(K=5.3, tau=0.05, theta=0.03, friction=0.02, Ts=0.01), **k})


def test_the_file_holds_every_setting_of_both_loops():
    names = set(VALUES)
    for loop in ("drive", "steer"):
        assert set(TuneSettings.names(loop)) <= names
        assert set(ExcitationSettings.names(loop)) <= names
    assert DRIVE.problems("drive") == [] and STEER.problems("steer") == []
    assert ObserverGateSettings.read(VALUES.__getitem__, "steer.observer_gate").ki_scale == 0.25


def test_a_program_ramps_holds_and_returns_to_zero():
    sp, rt = Excitation.program([(0.0, 0.1), (1.0, 0.5, 2.0), (0.0, 0.5)], 0.01)
    assert sp[0] == 0.0 and sp.max() == pytest.approx(1.0) and sp[-1] == 0.0
    assert rt.max() == pytest.approx(2.0)  # the ramp's rate, then a step back (rate 0)
    legs = Excitation.drive_legs([1.0, 9.0], 1.0, max_amp=4.0)
    assert [leg[0] for leg in legs] == [0.0, 1.0, -1.0, 4.0, -4.0, 0.0]  # clamped, alternating
    with pytest.raises(ValueError):
        Excitation.steer_legs([0.3, 0.5], 1.0, 0.6, rates=[0.4])


@pytest.mark.parametrize("kind", ["fopdt", "integrating"])
def test_the_fit_recovers_a_known_plant_from_closed_loop_data(kind):
    true = PlantModel(kind, K=6.0, tau=0.06, theta=0.03, friction=0.03, Ts=0.01)
    if kind == "fopdt":
        g, legs, rate = BASE_DRIVE, Excitation.drive_legs([1.0, 2.0, 3.0], 1.2, 4.0), math.inf
        sp, rt = Excitation.program(legs, 0.01, rate)
    else:
        g = PidGains(kp=2.0, ki=0.5, kd=0.05, kr=0.15, i_limit=0.4)
        sp, rt = Excitation.program(Excitation.steer_legs([0.3, 0.5], 1.5, 0.6, [0.4, 0.8]), 0.01)
    y, u = ClosedLoop.simulate(true, g, sp, rt, noise_std=0.001)
    m = SystemId.fit(kind, u, y, 0.01)
    # steering fits the smoothed derivative of the angle: about two samples more delay, which the
    # loop sees too
    extra = 0.02 if kind == "integrating" else 0.0
    assert pytest.approx(6.0, rel=0.15) == m.K
    assert pytest.approx(0.03 + extra, abs=0.011) == m.theta
    assert m.r2 > 0.9


def test_a_joint_that_never_moved_cannot_be_fitted():
    with pytest.raises(ValueError, match="hardly moved"):
        SystemId.fit("fopdt", np.zeros(300), np.zeros(300), 0.01)


def test_simc_gives_the_feedforward_the_model_implies_and_softer_gains_for_a_larger_tc():
    m = drive_model()
    stiff = SimcRules.gains(m, BASE_DRIVE, DRIVE, 1.0, "simc")
    soft = SimcRules.gains(m, BASE_DRIVE, DRIVE, 4.0, "simc")
    assert stiff.kv == pytest.approx(1 / 5.3) and stiff.ks == pytest.approx(0.02)
    assert soft.kp < stiff.kp and stiff.i_limit == BASE_DRIVE.i_limit  # the rest is copied
    assert stiff.ref_delay == pytest.approx(0.04) and stiff.ref_tau == pytest.approx(0.05)
    with_sp = SimcRules.gains(
        m, BASE_DRIVE, dataclasses.replace(DRIVE, predictor=True), 1.0, "simc"
    )
    assert with_sp.sp_k == 5.3 and with_sp.sp_delay == 0.03 and with_sp.kp > stiff.kp
    with pytest.raises(ValueError):
        SimcRules.gains(drive_model(K=-1.0), BASE_DRIVE, DRIVE, 1.0, "simc")


def test_an_aggressive_candidate_fails_the_gate_and_a_simc_one_passes():
    m = drive_model()
    good = SimcRules.gains(m, BASE_DRIVE, DRIVE, 4.0, "slow")
    assert GainGate.evaluate(m, good, DRIVE)[0] == []
    hot = dataclasses.replace(good, kp=good.kp * 20, ki=good.ki * 20)
    reasons, metrics = GainGate.evaluate(m, hot, DRIVE)
    assert any(r.startswith("Ms") for r in reasons) and metrics["ms"] > DRIVE.ms_max
    assert LoopMargins.peak_sensitivity(m, hot)[0] > LoopMargins.peak_sensitivity(m, good)[0]


def test_bounds_are_relative_to_the_present_gains_and_relaxing_raises_only_the_top():
    g = dataclasses.replace(BASE_DRIVE, kp=BASE_DRIVE.kp * 5)
    reasons = GainGate.bound_problems(g, BASE_DRIVE, DRIVE)
    assert reasons and GainGate.only_upper_bound_failed(reasons)
    assert GainGate.bound_problems(g, BASE_DRIVE, GainGate.relaxed(DRIVE)) == []
    assert not GainGate.only_upper_bound_failed(["held-out fit R2=0.5 < 0.8"])


def test_a_whole_tune_of_a_drive_wheel_is_accepted_and_bounded():
    true = drive_model()
    sp, rt = Excitation.program(Excitation.drive_legs([1.0, 2.0, 3.0], 1.2, 4.0), 0.01)
    y, u = ClosedLoop.simulate(true, BASE_DRIVE, sp, rt, noise_std=0.002)
    r = LoopTuner.tune("fl_drive", "fopdt", u, y, BASE_DRIVE, DRIVE, noise_sigma=0.002)
    assert r.accepted, r.reasons
    assert r.metrics["ms"] <= DRIVE.ms_max and r.gains.kv == pytest.approx(1 / r.model.K)


def test_a_wheel_unlike_the_other_three_is_flagged():
    models = [drive_model(), drive_model(), drive_model(), drive_model(K=10.0)]
    results = [
        TuneResult(f"{w}_drive", "fopdt", True, m) for w, m in zip("abcd", models, strict=True)
    ]
    flags = LoopTuner.consistency(results)
    assert list(flags) == ["d_drive"] and "K=10" in flags["d_drive"]


def test_the_rover_s_move_is_judged_against_the_limits_and_against_the_old_gains():
    s = STEER
    ok = dict(overshoot=0.05, ss_err=0.01, flips=0, sat_frac=0.0, iae=0.1, hold_jitter=0.001)
    assert VerifyJudge.faults(ok, s, sigma=0.0) == ([], [])
    bad = dict(ok, overshoot=1.0, flips=9, ss_err=0.2)
    why, _ = VerifyJudge.faults(bad, s, sigma=0.0)
    assert any("oscillates" in w for w in why) and any("overshoot" in w for w in why)
    rough_before = dict(bad, iae=0.5)
    assert VerifyJudge.no_worse(dict(bad, iae=0.45), rough_before, s)
    assert not VerifyJudge.no_worse(dict(bad, iae=0.9), rough_before, s)


def test_parked_hunting_is_only_judged_with_a_quiet_sensor():
    m = dict(overshoot=0.0, ss_err=0.0, flips=0, sat_frac=0.0, iae=0.1)
    m["hold_jitter"] = 4 * STEER.hold_jitter_max
    assert VerifyJudge.faults(m, STEER, sigma=0.0)[0]
    assert VerifyJudge.faults(m, STEER, sigma=1.0)[0] == []  # noise adds path: not judged


def test_the_controller_s_gains_are_its_shared_group_with_the_joint_s_own_over_it():
    gains = ControllerGains.resolve(
        {"drive.kp": 0.3, "drive.ki": 1.0, "fl_drive.kp": 0.5, "steer.kp": 9.0}
    )
    assert gains["fl_drive"].kp == 0.5 and gains["fr_drive"].kp == 0.3
    assert gains["fl_drive"].ki == 1.0 and gains["fl_steer"].kp == 9.0 and gains["fl_steer"].angular


def test_the_feedback_jitter_is_the_p95_lateness_inside_the_moves():
    log = SampleLog(["fl_drive"])
    for k in range(200):
        late = 0.05 if k % 10 == 0 else 0.0
        log.arrivals.append((k * 0.01 + late, k * 0.01))
    assert log.jitter([(0.0, 2.5)]) == pytest.approx(0.05)
    assert log.jitter([(10.0, 11.0)]) == 0.0  # fewer than 20 samples


def test_a_rough_slope_gain_from_the_drive_fit():
    k, _ = SlopeGain.from_fit(5.3, 0.026, 0.15, ts=0.01)
    assert k == pytest.approx(9.80665 * 0.026 / (0.15 * 5.3))
    assert SlopeGain.from_fit(5.3, 0.005, 0.15, ts=0.01)[0] is None  # tau under 2 samples
