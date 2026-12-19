"""wheel_boards parameters: the kind of each, the checks, the pairs and the restart settings."""

import math

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.boards.board_settings import WheelBoardSettings
from rover_drive_control.boards.wheel_parameters import WheelParameterTable
from rover_drive_control.command.send_pacer import SendPacer
from rover_drive_control.estimation.estimation_parameters import EstimationParameters
from rover_node_kit.node.live_changes import LIVE, RESTART

pytestmark = pytest.mark.unit

CURRENT = {
    "update_rate": 100.0,
    "min_send_interval": 0.008,
    "repeat_after": 0.02,
    "effort_timeout": 0.25,
    "max_duty": 0.9,
    "deadband": 0.05,
    "start_effort": 0.01,
    "stop_effort": 0.005,
    "wheel.steer_motor": "motor1",
    "wheel.drive_motor": "motor2",
}
TABLE = WheelParameterTable.build()


@pytest.mark.parametrize(
    "name",
    [
        "max_duty", "deadband", "start_effort", "stop_effort", "update_rate", "min_send_interval",
        "repeat_after", "effort_timeout", "feedback_max_wait", "max_stamp_offset",
        "drive_rate_window", "drive_speed_new_weight", "drive_speed_weight_period",
        "source_timeout", "health_timeout", "restart_delay",
        "joints.fr_steer.deadband",
    ],
)  # fmt: skip
def test_the_duty_pacing_window_and_timeout_values_are_live(name):
    assert TABLE.rows[name][0] == LIVE


@pytest.mark.parametrize(
    "name",
    [
        "feedback_source", "require_health", "state_depth", "command_depth", "topics.command",
        "topics.state", "topics.health", "wheel.steer_motor", "wheel.drive_motor",
        "joints.fl_drive.cmd_sign",
        "joints.fl_steer.read_sign", "joints.fr_drive.read_scale",
    ],
)  # fmt: skip
def test_the_source_depths_topics_wheel_map_and_signs_restart_the_node(name):
    assert TABLE.rows[name][0] == RESTART


@pytest.mark.parametrize("bad", [math.nan, math.inf, -0.1, 0.0])
@pytest.mark.parametrize(
    "name", ["effort_timeout", "source_timeout", "restart_delay", "update_rate"]
)
def test_a_time_or_rate_that_is_not_above_zero_is_refused(name, bad):
    assert TABLE.refusal({name: bad}, CURRENT)


@pytest.mark.parametrize(
    "changed",
    [
        {"max_duty": 1.5},
        {"max_duty": 0.04},  # below the deadband
        {"deadband": 0.95},
        {"deadband": -0.1},
        {"start_effort": 0.001},  # below stop_effort
        {"stop_effort": 0.02},  # above start_effort
        {"start_effort": 0.001, "stop_effort": math.nan},
        {"update_rate": 20.0},  # repeat_after is below the new period of 0.05 s
        {"update_rate": 1000.0},  # the period 0.001 is below min_send_interval
        {"repeat_after": 0.5},  # above effort_timeout
        {"effort_timeout": 0.01},  # below repeat_after
        {"joints.fl_drive.deadband": 0.95},
        {"wheel.steer_motor": "motor2"},
        {"wheel.steer_motor": "motor3"},
        {"joints.fl_steer.cmd_sign": 2.0},
        {"topics.command": "hw/command"},
        {"state_depth": 0},
        {"require_health": 1},
        {"feedback_source": "other"},
        {"no_such_name": 1.0},
    ],
)
def test_a_bad_value_is_refused_with_its_reason(changed):
    assert TABLE.refusal(changed, CURRENT)


def test_values_that_fit_together_pass():
    assert TABLE.refusal({"update_rate": 50.0}, CURRENT) == ""
    assert TABLE.refusal({"start_effort": 0.03, "stop_effort": 0.02}, CURRENT) == ""
    assert TABLE.refusal({"max_duty": 0.5, "deadband": 0.1}, CURRENT) == ""


def test_a_joint_deadband_is_judged_against_max_duty():
    assert TABLE.refusal({"joints.fl_drive.deadband": 0.3, "max_duty": 0.2}, CURRENT)
    assert TABLE.refusal({"joints.fl_drive.deadband": 0.3}, CURRENT) == ""


def read_values(**changes):
    return {
        "feedback_source": "real",
        "require_health": True,
        "state_depth": 5,
        "command_depth": 1,
        "topics.command": "hw/{w}/command",
        "topics.state": "hw/{w}/state",
        "topics.health": "hw/{w}/health",
        "wheel.steer_motor": "motor1",
        "wheel.drive_motor": "motor2",
        **changes,
    }


def read(**changes):
    return WheelBoardSettings.read(read_values(**changes).__getitem__, {"fr_steer.cmd_sign": -1.0})


def test_the_restart_settings_are_read_with_the_signs_of_every_joint():
    settings = read()
    assert settings.cmd_sign["fr_steer"] == -1.0 and settings.cmd_sign["fl_drive"] == 1.0
    assert settings.topics["command"] == "hw/{w}/command" and settings.state_depth == 5


@pytest.mark.parametrize(
    ("changes", "named"),
    [
        ({"feedback_source": "x"}, "feedback_source"),
        ({"require_health": "yes"}, "require_health"),
        ({"topics.state": "hw/state"}, "topics.state"),
        ({"wheel.drive_motor": "motor1"}, "must differ"),
        ({"command_depth": 0}, "command_depth"),
    ],
)
def test_a_bad_restart_value_stops_the_rebuild_and_names_the_parameter(changes, named):
    with pytest.raises(ValueError, match=named):
        read(**changes)


def test_the_pacer_takes_new_spacings_and_keeps_its_state():
    pacer = SendPacer(0.008, 0.01, 0.02)
    pacer.sent(1.0)
    pacer.configure(0.004, 0.005, 0.01)
    assert (pacer.min_interval, pacer.period, pacer.repeat_after) == (0.004, 0.005, 0.01)
    assert pacer.last == 1.0


@pytest.mark.parametrize("bad", [0.0, 2.0, math.nan])
def test_a_read_sign_other_than_plus_or_minus_one_is_refused(bad):
    assert TABLE.refusal({"joints.br_drive.read_sign": bad}, CURRENT)


@pytest.mark.parametrize("bad", [0.0, -1.9, math.nan, math.inf])
def test_a_read_scale_that_is_not_above_zero_is_refused(bad):
    assert TABLE.refusal({"joints.fr_drive.read_scale": bad}, CURRENT)


def test_a_read_scale_above_zero_passes():
    assert TABLE.refusal({"joints.fr_drive.read_scale": 1.9}, CURRENT) == ""


def test_a_joint_with_no_read_scale_reads_as_it_is():
    settings = read()
    assert set(settings.read_scale.values()) == {1.0}


def test_the_read_scale_of_a_joint_is_read_with_the_others():
    settings = WheelBoardSettings.read(
        read_values().__getitem__, {"fr_drive.read_scale": 1.9, "fr_drive.read_sign": -1.0}
    )
    assert settings.read_scale["fr_drive"] == 1.9 and settings.read_scale["fl_drive"] == 1.0
    assert settings.read_sign["fr_drive"] == -1.0


ENCODERS = {
    "steer_mag_counts_per_rev": 4096.0,
    "steer_quad_counts_per_rev": 16128.0,
    "drive_ticks_per_rev": 10562.0,
}
FILTER = {
    "steer_filter.q_angle": 1.0,
    "steer_filter.q_rate": 10.0,
    "steer_filter.r_encoder": 2.0e-6,
    "steer_filter.r_magnet": 4.5e-6,
    "steer_filter.r_rate": 2.5e-6,
    "steer_filter.motor_time_constant": 0.15,
    "steer_filter.slip_limit": 0.1745,
    "steer_filter.slip_hold": 1.0,
    "steer_filter.magnet_timeout": 0.2,
    "steer_filter.encoder_stall": 3.0,
    "steer_filter.max_step": 0.05,
    "drive_rate_window": 0.04,
    "drive_speed_new_weight": 0.05,
    "drive_speed_weight_period": 0.01,
}


@pytest.mark.parametrize("name", [n for n in FILTER if n.startswith("steer_filter.")])
def test_every_steering_filter_value_is_live_and_above_zero(name):
    assert TABLE.rows[name][0] == LIVE
    assert TABLE.refusal({name: 0.0}, CURRENT)
    assert TABLE.refusal({name: math.nan}, CURRENT)
    assert TABLE.refusal({name: FILTER[name] * 2.0}, CURRENT) == ""


@pytest.mark.parametrize("bad", [0.0, -0.05, 1.01, math.nan])
def test_the_weight_of_a_new_speed_is_above_0_and_at_most_1(bad):
    assert TABLE.refusal({"drive_speed_new_weight": bad}, CURRENT)
    assert TABLE.refusal({"drive_speed_new_weight": 1.0}, CURRENT) == ""


@pytest.mark.parametrize("name", ["steer_filter.fr.r_magnet", "steer_filter.bl.r_rate"])
def test_a_wheel_may_have_its_own_magnet_and_rate_noise_live(name):
    assert TABLE.rows[name][0] == LIVE
    assert TABLE.refusal({name: -1.0}, CURRENT)


def estimation(has=(), **changes):
    values = {**FILTER, **changes}
    return EstimationParameters.read(values.__getitem__, set(has).__contains__, ENCODERS)


def test_the_estimation_settings_of_every_wheel_come_from_the_values_and_the_encoders():
    settings = estimation()
    assert set(settings) == {"fr", "fl", "br", "bl"}
    track = settings["fr"]
    assert track.drive.ticks_per_rev == 10562.0 and track.drive.rate_window == 0.04
    assert track.drive.average.new_weight == 0.05
    assert track.drive.average.weight_period == 0.01
    assert track.steer.magnet_counts_per_rev == 4096.0
    assert track.steer.encoder_counts_per_rev == 16128.0
    assert track.steer.noise.r_magnet == 4.5e-6 and track.steer.slip_limit == 0.1745


def test_a_wheel_with_its_own_noise_takes_it_and_the_others_keep_the_common_one():
    own = {"steer_filter.br.r_magnet": 1.0e-6, "steer_filter.br.r_rate": 3.0e-6}
    settings = estimation(has=own, **own)
    assert settings["br"].steer.noise.r_magnet == 1.0e-6
    assert settings["br"].steer.noise.r_rate == 3.0e-6
    assert settings["bl"].steer.noise.r_magnet == 4.5e-6


@pytest.mark.parametrize(
    ("changes", "named"),
    [
        ({"steer_filter.q_angle": 0.0}, "steer_filter.q_angle"),
        ({"steer_filter.slip_hold": math.nan}, "steer_filter.slip_hold"),
        ({"drive_rate_window": -0.04}, "drive_rate_window"),
        ({"drive_speed_new_weight": 1.5}, "drive_speed_new_weight"),
        ({"drive_speed_weight_period": 0.0}, "drive_speed_weight_period"),
    ],
)
def test_a_bad_estimation_value_names_the_parameter(changes, named):
    with pytest.raises(ValueError, match=named):
        estimation(**changes)


def test_the_real_rover_sends_its_duties_to_the_command_mux_of_each_board():
    """The board node's mux owns hw/<w>/command on the rover; wheel_boards feeds its input."""
    blocks = yaml.safe_load(ConfigFiles().path("mobility/targets/real_drive.yaml").read_text())
    topics = blocks["wheel_boards"]["ros__parameters"]["topics"]
    assert topics["command"] == "hw/{w}/controls_command"
