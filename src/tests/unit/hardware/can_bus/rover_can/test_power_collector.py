"""PowerCollector: the Pi's supply and temperature from its firmware."""

import pytest
from fake_machine import FakeFiles, FakeRunner
from rover_can_supervisor.collectors.power import PowerCollector

pytestmark = pytest.mark.unit

THROTTLED = "vcgencmd get_throttled"
TEMP = "vcgencmd measure_temp"
FIRMWARE = "/sys/devices/platform/soc/soc:firmware/get_throttled"
THERMAL = "/sys/class/thermal/thermal_zone0/temp"


def power(throttled="0x0", temp="52.1", **given):
    runner = FakeRunner({THROTTLED: (0, f"throttled={throttled}\n"), TEMP: (0, f"temp={temp}'C\n")})
    return PowerCollector(
        runner, FakeFiles(), temperature_warn=80.0, timeout=3.0, **given
    ).collect()


def test_a_clean_supply_is_ok_with_its_temperature():
    reading = power()
    assert reading.under_voltage is False
    report = reading.reports[0]
    assert report.level == "ok"
    assert report.values["power_throttled"] == "0x0"
    assert report.values["power_under_voltage_now"] == "false"
    assert report.values["soc_temperature"] == "52.1"


def test_under_voltage_now_is_an_error():
    reading = power("0x50005")
    report = reading.reports[0]
    assert reading.under_voltage is True
    assert report.level == "error"
    assert "under-voltage now" in report.text
    assert report.values["power_under_voltage_now"] == "true"
    assert report.values["power_under_voltage_since_boot"] == "true"
    assert report.values["power_throttled_now"] == "true"


def test_an_under_voltage_since_boot_is_a_warning_and_still_a_finding():
    reading = power("0x50000")
    assert reading.under_voltage is True
    assert reading.reports[0].level == "warn"
    assert reading.reports[0].text.startswith("under-voltage since boot")


@pytest.mark.parametrize(
    ("bits", "key", "words"),
    [
        (0x2, "power_frequency_capped_now", "frequency capped now"),
        (0x8, "power_soft_temperature_limit_now", "soft temperature limit now"),
        (0x20000, "power_frequency_capped_since_boot", "frequency was capped since boot"),
        (0x80000, "power_soft_temperature_limit_since_boot", "soft temperature limit since boot"),
    ],
)
def test_the_other_bits(bits, key, words):
    report = power(hex(bits)).reports[0]
    assert report.values[key] == "true"
    assert words in report.text


def test_a_hot_soc_is_a_warning():
    report = power(temp="83.4").reports[0]
    assert report.level == "warn"
    assert report.text == "soc temperature 83.4 C, warn at 80 C"


def test_the_firmware_file_and_thermal_zone_stand_in_without_vcgencmd():
    files = FakeFiles({FIRMWARE: "327685\n", THERMAL: "61250\n"})
    reading = PowerCollector(FakeRunner(), files, temperature_warn=80.0, timeout=3.0).collect()
    assert reading.under_voltage is True
    assert reading.reports[0].values["soc_temperature"] == "61.2"


def test_a_machine_that_is_no_pi_is_not_available():
    reading = PowerCollector(
        FakeRunner(), FakeFiles(), temperature_warn=80.0, timeout=3.0
    ).collect()
    assert reading.under_voltage is False
    report = reading.reports[0]
    assert report.level == "ok"
    assert report.values["power"] == "n/a (no vcgencmd and no firmware file: not a Raspberry Pi)"
