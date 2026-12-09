"""Unity in lockstep without ROS, and the link presets."""

from pathlib import Path

import pytest
import yaml
from rover_unity.link.link_config import LinkConfig
from rover_unity.link.link_emulator import LinkEmulator
from rover_unity.lockstep.lockstep import Lockstep

pytestmark = pytest.mark.unit

LINKS = Path(__file__).resolve().parents[4] / "simulation/rover_unity/config/links"
MOTORS = LINKS.parents[3] / "description/rover_description/config/rover_motors.yaml"


def stepping(**link):
    emulator = LinkEmulator(LinkConfig(**link), ["fl_steer"], ["fl_drive"], tol=0.0025)
    return Lockstep(
        emulator, effort_timeout=0.25, physics_dt=0.005, max_step=0.01, reply_timeout=0.2
    )


def state(machine, t, wall=0.0):
    return machine.on_state(t, {"fl_steer": 0.0}, {"fl_drive": 1.0}, {"fl_drive": t}, wall)


def test_unity_is_answered_once_the_controller_has_answered():
    machine = stepping()
    samples, reply = state(machine, 1.0)
    assert len(samples) == 1 and reply is None
    t, duration, effort = machine.on_command(1.0, {"fl_drive": 0.5, "fl_steer": 0.0})
    assert t == 1.0 and 0.005 <= duration <= 0.01 and effort["fl_drive"] == 0.5
    assert state(machine, 1.0)[1] == (t, duration, effort)  # sent again: the same answer


def test_a_silent_controller_is_stepped_past_and_then_not_waited_for():
    machine = stepping()
    for k in range(3):
        _, reply = state(machine, 1.0 + 0.01 * k, wall=float(k))
        assert reply is None and machine.check(k + 0.1) is None
        assert machine.check(k + 0.3)[2]["fl_drive"] == 0.0
    samples, reply = state(machine, 1.03, wall=3.0)
    assert samples and reply is not None and machine.timeouts == 3
    machine.on_command(1.03, {"fl_drive": 0.2, "fl_steer": 0.0})
    assert state(machine, 1.04, wall=4.0)[1] is None  # it answers again, so it is waited for


def test_an_old_command_stops_the_motors_on_unitys_clock():
    machine = stepping()
    state(machine, 1.0)
    machine.on_command(1.0, {"fl_drive": 0.5, "fl_steer": 0.0})
    machine.waits = False
    assert state(machine, 1.2)[1][2]["fl_drive"] == 0.5
    assert state(machine, 1.3)[1][2]["fl_drive"] == 0.0


@pytest.mark.parametrize(
    "name, rate", [("rover", 55.0), ("rover_fast", 180.0), ("rover_today", 5.0)]
)
def test_the_link_presets_load_and_carry_the_rovers_steering_sensor(name, rate):
    path = LINKS / f"{name}.yaml"
    link = yaml.safe_load(path.read_text())["unity_adapter"]["ros__parameters"]["link"]
    config = LinkConfig.from_dict(link)
    counts = yaml.safe_load(MOTORS.read_text())["rover_motors"]["encoders"]
    assert config.fb_rate == rate and not config.is_zero()
    assert config.steer_quant == pytest.approx(6.2831853 / counts["steer_mag_counts_per_rev"], 1e-5)
