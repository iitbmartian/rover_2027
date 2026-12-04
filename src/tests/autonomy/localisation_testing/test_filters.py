"""Only one launch of a comparison owns what there may only be one of."""

import pytest
from localisation_testing.filters import CHAIN_OWNER, FILTERS, launch_command

pytestmark = pytest.mark.unit


def test_only_one_launch_owns_the_chain_the_gps_conversion_and_the_transform():
    commands = {n: launch_command(n, imu=True, gps=True, noisy=True) for n in FILTERS}
    owner = commands.pop(CHAIN_OWNER)
    assert "noisy_wheels:=true" in owner
    assert not {"wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false"} & set(owner)
    for name, command in commands.items():
        assert {"wheel_chain:=false", "publish_tf:=false", "gps_conversion:=false"} <= set(command)
        assert f"odom_topic:=/compare/{name}" in command
        assert {"use_imu:=true", "use_gps:=true"} <= set(command)


def test_sensors_are_off_unless_asked_for():
    command = launch_command("ukf")
    assert {"use_imu:=false", "use_gps:=false", "use_sim_time:=false"} <= set(command)
