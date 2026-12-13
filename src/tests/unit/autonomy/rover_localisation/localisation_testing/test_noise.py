"""The sensor noise set for a test reaches the parameters of every node, and no file is changed."""

import pytest
from localisation_testing import forwarding, noise
from localisation_testing.filters import ALGORITHMS
from localisation_testing.plan import Selection, make_plan
from localisation_testing.scenarios import SETUPS
from rover_localization_base.base_settings import default_base_path, load_base, simulator_noise

pytestmark = pytest.mark.unit

ODD = {
    "wheel_speed": 1.5,
    "steering": 0.01,
    "gps_horizontal": 0.3,
    "gps_vertical": 0.6,
    "imu_gyro": 0.004,
    "imu_accel": 0.05,
    "imu_tilt_variance": 0.2,
    "imu_yaw_variance": 0.07,
}


@pytest.fixture
def changed(tmp_path):
    return noise.write(tmp_path / "run_base.yaml", ODD)


def test_a_run_gets_a_copy_with_the_changes_and_the_base_file_stays(changed):
    with open(default_base_path()) as f:
        before = f.read()
    assert noise.values(load_base(changed)) == ODD
    assert noise.defaults() != ODD
    with open(default_base_path()) as f:
        assert f.read() == before
    assert load_base(changed)["imu"]["orientation_variance"] == [0.2, 0.2, 0.07]


def test_the_simulator_gets_the_noise(changed):
    given = simulator_noise(load_base(changed))
    assert (given["gps_horizontal_stddev"], given["gps_vertical_stddev"]) == (0.3, 0.6)
    assert (given["imu_gyro_noise_stddev"], given["imu_accel_noise_stddev"]) == (0.004, 0.05)


def test_every_node_that_uses_a_noise_gets_it(changed):
    wanted = forwarding.expected(changed, list(ALGORITHMS), SETUPS["noisy_wheels_imu_gps"])
    for wheel in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        assert wanted[wheel]["noise_stddev"] == 1.5
        assert wanted[wheel]["steer_noise_stddev"] == 0.01
    gps = 0.0001 + 0.3**2
    assert wanted["gps_relay"]["horizontal_variance"] == pytest.approx(gps)
    assert wanted["covariance_relay"]["orientation_variance"] == [0.2, 0.2, 0.07]
    gyro = wanted["covariance_relay"]["angular_velocity_variance"]
    assert gyro == pytest.approx([0.01 + 0.004**2] * 3)
    for node in ("ukf_custom_node", "aekf_node", "aekf_paper_node", "histogram_filter_node"):
        assert wanted[node]["sources.gps.default_variance"] == pytest.approx(gps), node
        assert wanted[node]["sources.imu.default_variance"] == pytest.approx(gyro[0]), node
    assert wanted["histogram_filter_node"]["sources.imu.yaw_variance"] == 0.07
    for node in ("ekf_filter_node", "ukf_filter_node"):
        assert wanted[node]["imu0"] == "imu_relay" and wanted[node]["odom5"] == "odometry/gps"


def test_the_sensor_setup_decides_what_the_nodes_are_expected_to_have(changed):
    wanted = forwarding.expected(changed, ["ekf"], SETUPS["wheels"])
    assert "gps_relay" not in wanted and "imu0" not in wanted["ekf_filter_node"]
    assert "noise_stddev" not in wanted["wheel_fl"]
    assert wanted["ekf_filter_node"]["publish_tf"] is False


def test_wheel_odometry_is_expected_to_leave_the_imu_relay_and_the_sensors_as_chosen(changed):
    wanted = forwarding.expected(
        changed, ["ekf", "aekf"], SETUPS["wheels_imu"], wheel_inputs=("wheel_odometry",)
    )
    assert "wheel_fl" not in wanted and "steer_wheel_splitter" not in wanted
    assert "covariance_relay" in wanted
    assert wanted["ekf_filter_node"]["odom0"] == "mobility/wheel_odom"
    assert wanted["ekf_filter_node"]["imu0"] == "imu_relay"
    assert wanted["aekf_node"]["wheel_input"] == "wheel_odometry"
    assert wanted["aekf_node"]["use_imu"] is True
    assert wanted["aekf_node"]["sources.body_yaw.topic"] == "mobility/wheel_odom"


def test_a_difference_between_chosen_and_running_is_named():
    wanted = {"a": {"x": 1.0, "flag": True, "list": [1.0, 2.0]}, "b": {"y": "odom"}}
    assert forwarding.mismatches(wanted, {"a": {**wanted["a"], "x": 1}, "b": wanted["b"]}) == []
    wrong = forwarding.mismatches(wanted, {"a": {"x": 1.5, "flag": 1, "list": [1.0]}})
    assert [line.split(":")[0] for line in wrong] == ["a x", "a flag", "a list", "b y"]


@pytest.mark.parametrize(
    "changes,message",
    [
        ({"radar": 1}, "unknown noise setting radar"),
        ({"gps_horizontal": "much"}, "is not a number"),
        ({"imu_gyro": -1}, "0 or more"),
        ({"imu_yaw_variance": 0}, "above 0"),
        ({"wheel_speed": "nan"}, "0 or more"),
    ],
)
def test_what_cannot_be_a_noise_is_refused(changes, message):
    with pytest.raises(ValueError, match=message):
        noise.check(changes)
    with pytest.raises(ValueError, match=message):
        make_plan(Selection(("ekf",), quick=("clean",), noise=tuple(changes.items())))


def test_a_command_line_gives_name_and_value():
    assert noise.parse(["imu_gyro=0.1", "steering=0"]) == {"imu_gyro": 0.1, "steering": 0.0}
    with pytest.raises(ValueError, match="name=value"):
        noise.parse(["imu_gyro"])


def test_two_wheel_inputs_expect_a_filter_of_each_and_the_chain_for_both(changed):
    both = ("individual_wheels", "wheel_odometry")
    wanted = forwarding.expected(
        changed, ["ekf", "aekf"], SETUPS["noisy_wheels_imu"], wheel_inputs=both
    )
    assert "wheel_fl" in wanted and "noisy_wheel_odometry" in wanted
    assert wanted["ekf_filter_node_individual_wheels"]["odom0"] == "wheel_fl/odom_relayed"
    assert wanted["ekf_filter_node_wheel_odometry"]["odom0"] == "wheel_odom/noisy"
    assert wanted["aekf_node_wheel_odometry"]["wheel_input"] == "wheel_odometry"
    assert wanted["aekf_node_individual_wheels"]["wheel_input"] == "individual_wheels"
    assert "ekf_filter_node" not in wanted
