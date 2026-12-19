"""config/localization.yaml: what each switch changes, and that a wrong entry is refused."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_localization_base.base_settings import load_library_filter
from rover_localization_base.rl_settings import (
    FILTER_SWITCHES,
    STATE,
    filter_parameters,
    navsat_parameters,
    switches,
)

pytestmark = pytest.mark.unit

FILE = Path(get_package_share_directory("rover_ekf")) / "config" / "localization.yaml"
IMU_FLAGS = [False] * 3 + [True, True, False] + [False] * 3 + [True] * 3 + [False] * 3
WHEEL_FLAGS = [False] * 6 + [True] * 3 + [False] * 6


@pytest.fixture
def settings():
    return load_library_filter(FILE, "ekf")


def given(**kwargs):
    return {k: str(v) for k, v in kwargs.items()}


def test_the_file_as_shipped_fuses_the_wheels_only(settings):
    on = switches(settings, FILTER_SWITCHES)
    assert on == {
        "use_imu": False,
        "use_gps": False,
        "publish_tf": True,
        "wheel_chain": True,
        "high_rate": False,
        "use_sim_time": False,
        "wheel_input": "individual_wheels",
        "noisy_wheels": False,
    }
    params = filter_parameters(settings, on, "ekf")
    assert params["two_d_mode"] is True
    assert params["frequency"] == 50.0
    assert params["odom0"] == "wheel_fl/odom_relayed" and params["odom3"] == "wheel_rr/odom_relayed"
    assert [params[f"odom{i}_config"] for i in range(4)] == [WHEEL_FLAGS] * 4
    assert params["odom4"] == "mobility/wheel_odom"
    assert [i for i, v in enumerate(params["odom4_config"]) if v] == [11]  # vyaw only
    assert "imu0" not in params and "odom5" not in params


def test_a_launch_argument_wins_over_the_file_and_an_empty_one_does_not(settings):
    on = switches(
        settings,
        FILTER_SWITCHES,
        given(use_imu="True", use_gps="1", publish_tf="", use_sim_time="false"),
    )
    assert (on["use_imu"], on["use_gps"], on["publish_tf"], on["use_sim_time"]) == (
        True,
        True,
        True,
        False,
    )
    with pytest.raises(ValueError, match="true or false"):
        switches(settings, FILTER_SWITCHES, given(use_imu="maybe"))
    with pytest.raises(ValueError, match="unknown switch"):
        switches(settings, FILTER_SWITCHES, given(use_radar="true"))


def test_the_imu_adds_roll_pitch_and_the_rates_and_turns_the_filter_3d(settings):
    params = filter_parameters(
        settings, switches(settings, FILTER_SWITCHES, given(use_imu=True)), "ekf"
    )
    assert params["imu0"] == "imu_relay"
    assert params["imu0_config"] == IMU_FLAGS
    assert params["imu0_relative"] is False
    assert params["two_d_mode"] is False


def test_gps_adds_x_and_y(settings):
    params = filter_parameters(
        settings, switches(settings, FILTER_SWITCHES, given(use_gps=True)), "ekf"
    )
    assert params["odom5"] == "odometry/gps"
    assert [i for i, v in enumerate(params["odom5_config"]) if v] == [0, 1]
    assert params["two_d_mode"] is True


def test_the_matrices_are_the_15_values_on_the_diagonal(settings):
    params = filter_parameters(settings, switches(settings, FILTER_SWITCHES), "ekf")
    q, p = params["process_noise_covariance"], params["initial_estimate_covariance"]
    assert len(q) == len(p) == 225
    assert q[::16] == settings["ekf"]["process_noise_diagonal"]
    assert p[::16] == settings["ekf"]["initial_estimate_diagonal"]
    assert sum(1 for v in q if v) == sum(1 for v in p if v) == 15


def test_publish_tf_and_the_clock_follow_the_switches(settings):
    on = switches(settings, FILTER_SWITCHES, given(publish_tf=False, use_sim_time=True))
    params = filter_parameters(settings, on, "ekf")
    assert params["publish_tf"] is False
    assert params["use_sim_time"] is True


def test_high_rate_uses_every_sample(settings):
    on = switches(settings, FILTER_SWITCHES, given(high_rate=True, use_imu=True))
    params = filter_parameters(settings, on, "ekf")
    assert params["frequency"] == 100.0
    queues = [params[k] for k in ("odom0_queue_size", "odom4_queue_size", "imu0_queue_size")]
    assert queues == [100] * 3


def test_navsat_takes_its_imu_topic_apart_from_the_parameters(settings):
    params, imu_topic = navsat_parameters(
        settings, switches(settings, FILTER_SWITCHES, given(use_sim_time=True))
    )
    assert imu_topic == "imu_relay"
    assert "imu_topic" not in params
    assert params["use_sim_time"] is True and params["use_odometry_yaw"] is False


@pytest.mark.parametrize(
    "edit,message",
    [
        (lambda s: s["ekf"].update(process_noise_diagonal=[0.1] * 14), "needs 15 values"),
        (lambda s: s["ekf"].update(initial_estimate_diagonal=[-1.0] * 15), "not negative"),
        (lambda s: s["sources"]["imu"].update(fuse=["roll", "yawn"]), "unknown states"),
        (lambda s: s["switches"].update(use_imu="sometimes"), "true or false"),
    ],
)
def test_a_wrong_entry_is_refused_by_name(settings, edit, message):
    edit(settings)
    with pytest.raises(ValueError, match=message):
        on = switches(settings, FILTER_SWITCHES, given(use_imu=True))
        filter_parameters(settings, on, "ekf")


def test_a_file_without_its_section_is_refused(tmp_path):
    data = yaml.safe_load(FILE.read_text())
    data.pop("ekf")
    path = tmp_path / "no_ekf.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="lacks"):
        load_library_filter(path, "ekf")
    with pytest.raises(ValueError, match="cannot read"):
        load_library_filter(tmp_path / "missing.yaml", "ekf")


def test_the_launch_file_takes_every_value_from_the_file_unless_told_otherwise():
    # an empty argument means the file's value, so that a value is only ever written in one place
    import importlib.util

    from launch.actions import DeclareLaunchArgument

    spec = importlib.util.spec_from_file_location(
        "launch_file", FILE.parents[1] / "launch" / "ekf.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    defaults = {
        e.name: e.default_value
        for e in module.generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert "use_sim_time" in defaults
    assert all(
        "".join(getattr(part, "text", "") for part in value) == "" for value in defaults.values()
    )
    # and the real clock is what the file says, the real rover has no /clock
    assert load_library_filter(FILE, "ekf")["switches"]["use_sim_time"] is False


def test_wheel_odometry_replaces_the_wheels_and_the_other_sensors_follow_the_switches(settings):
    on = switches(
        settings,
        FILTER_SWITCHES,
        given(wheel_input="wheel_odometry", use_imu="true", use_gps="true"),
    )
    assert (on["use_imu"], on["use_gps"]) == (True, True)
    params = filter_parameters(settings, on, "ekf")
    assert params["odom0"] == "mobility/wheel_odom"
    assert [STATE[i] for i, v in enumerate(params["odom0_config"]) if v] == ["vx", "vy", "vyaw"]
    assert not any(key.startswith(("odom1", "odom2", "odom3", "odom4")) for key in params)
    assert "imu0" in params and params["odom5"] == "odometry/gps"
    plain = filter_parameters(
        settings, switches(settings, FILTER_SWITCHES, given(wheel_input="wheel_odometry")), "ekf"
    )
    assert "imu0" not in plain and "odom5" not in plain


def test_individual_wheels_and_the_other_sensors_follow_the_switches(settings):
    on = switches(settings, FILTER_SWITCHES, given(wheel_input="individual_wheels", use_imu="true"))
    params = filter_parameters(settings, on, "ekf")
    assert on["use_imu"] is True and "imu0" in params and "odom4" in params


def test_a_wheel_input_that_is_not_one_of_the_two_is_refused(settings):
    with pytest.raises(ValueError, match="wheel_input"):
        switches(settings, FILTER_SWITCHES, given(wheel_input="both"))


def test_wheel_odometry_with_noisy_wheels_reads_the_noisy_copy(settings):
    on = switches(
        settings, FILTER_SWITCHES, given(wheel_input="wheel_odometry", noisy_wheels="true")
    )
    assert filter_parameters(settings, on, "ekf")["odom0"] == "wheel_odom/noisy"
    clean = switches(settings, FILTER_SWITCHES, given(wheel_input="wheel_odometry"))
    assert filter_parameters(settings, clean, "ekf")["odom0"] == "mobility/wheel_odom"
