"""A run says what is not built before it starts a simulator."""

from types import SimpleNamespace

import pytest
from ament_index_python.packages import PackageNotFoundError
from localisation_testing import installed

pytestmark = pytest.mark.unit

BOTH = ("individual_wheels", "wheel_odometry")


def setup(**changes):
    return SimpleNamespace(**{"noisy": False, "gps": False, **changes})


def test_the_noise_node_is_needed_only_with_noise_and_wheel_odometry():
    noisy = installed.needed(setup(noisy=True), ["wheel_odometry"])
    assert ("rover_localization_base", "noisy_wheel_odometry.py") in noisy
    assert ("rover_localization_base", "noisy_wheel_odometry.py") not in installed.needed(
        setup(noisy=True), ["individual_wheels"]
    )
    assert ("rover_localization_base", "steer_wheel_relay") not in noisy
    assert ("rover_localization_base", "steer_wheel_relay") in installed.needed(setup(), BOTH)


def test_what_is_not_installed_is_named_with_the_package_to_build(tmp_path):
    lib = tmp_path / "lib" / "pkg"
    lib.mkdir(parents=True)
    (lib / "here").write_text("")

    def prefix(package):
        if package == "gone":
            raise PackageNotFoundError(package)
        return str(tmp_path)

    found = installed.missing([("pkg", "here"), ("pkg", "late"), ("gone", "x")], prefix)
    assert found == [("pkg", "late"), ("gone", "x")]
    with pytest.raises(
        RuntimeError, match="rover_localization_base/noisy_wheel_odometry.py.*rover build"
    ):
        installed.require(setup(noisy=True), ["wheel_odometry"], lambda package: str(tmp_path))
