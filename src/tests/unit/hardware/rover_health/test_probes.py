"""The computer probes, run on fake /sys and /proc trees of a Pi 5, a Jetson and a NUC."""

import math
import sys

import pytest
from rover_health.computer import probes as probes_module
from rover_health.computer.probes import (
    ComputerProbes,
    ProbeRoot,
    ProbeSettings,
    SystemCommand,
    ThrottleFlags,
)

pytestmark = pytest.mark.unit

# the real file lives in a folder named soc:firmware, which Windows cannot create, so the test
# points the probe at a folder without the colon
FIRMWARE_FILE = "sys/firmware_flags/get_throttled"
PMIC = (
    "   3V7_WL_SW_A current(0)=0.00439194A\n"
    "   3V3_SYS_A current(1)=0.07120000A\n"
    "   3V3_SYS_V volt(8)=3.29604000V\n"
    "   EXT5V_V volt(24)=5.06654000V\n"
)


class FakeCommand:
    """Answers a command line with the text it was given, or None like a missing command."""

    def __init__(self, answers=None):
        self.answers = {tuple(args): text for args, text in (answers or {}).items()}
        self.asked = []

    def run(self, args, timeout):
        self.asked.append((tuple(args), timeout))
        return self.answers.get(tuple(args))


def write(root, files):
    for relative, text in files.items():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    return root


def probes(root, command=None, pattern="cpu-thermal", timeout=2.0):
    settings = ProbeSettings(cpu_pattern=pattern, command_timeout=timeout)
    return ComputerProbes(ProbeRoot(root), command or FakeCommand(), settings)


COMMON = {
    "proc/loadavg": "0.52 0.40 0.30 1/200 1234\n",
    "proc/meminfo": "MemTotal:        8000000 kB\nMemFree: 100 kB\nMemAvailable:    6000000 kB\n",
    "proc/uptime": "1234.56 4000.00\n",
    "sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq": "2400000\n",
}


@pytest.fixture
def pi5(tmp_path):
    files = {
        **COMMON,
        "sys/class/thermal/thermal_zone0/type": "cpu-thermal\n",
        "sys/class/thermal/thermal_zone0/temp": "51500\n",
    }
    return write(tmp_path, files)


def test_a_pi_5_gives_its_temperature_frequency_load_memory_and_uptime(pi5):
    sample = probes(pi5).read()
    assert sample.cpu_temperature == 51.5
    assert (sample.temperature_names, sample.temperatures) == (("cpu-thermal",), (51.5,))
    assert sample.cpu_frequency == 2400.0
    assert sample.load_1m == 0.52
    assert sample.memory_used == pytest.approx(0.25)
    assert sample.uptime == 1234.56
    assert 0.0 < sample.disk_used <= 1.0


def test_a_jetson_takes_the_hottest_sensor_that_matches_the_cpu_pattern(tmp_path):
    zones = {"cpu-thermal": 45000, "gpu-thermal": 44000, "soc0-thermal": 43000, "tj-thermal": 46000}
    files = dict(COMMON)
    for number, (name, milli) in enumerate(zones.items()):
        files[f"sys/class/thermal/thermal_zone{number}/type"] = f"{name}\n"
        files[f"sys/class/thermal/thermal_zone{number}/temp"] = f"{milli}\n"
    sample = probes(write(tmp_path, files), pattern="cpu-thermal|tj-thermal").read()
    assert sample.cpu_temperature == 46.0
    assert sample.temperature_names == ("cpu-thermal", "gpu-thermal", "soc0-thermal", "tj-thermal")
    assert sample.temperatures == (45.0, 44.0, 43.0, 46.0)
    assert sample.throttle is None


def test_a_nuc_reads_the_hwmon_sensors_with_their_labels(tmp_path):
    files = {
        **COMMON,
        "sys/class/hwmon/hwmon0/name": "coretemp\n",
        "sys/class/hwmon/hwmon0/temp1_input": "60000\n",
        "sys/class/hwmon/hwmon0/temp1_label": "Package id 0\n",
        "sys/class/hwmon/hwmon0/temp2_input": "58000\n",
        "sys/class/hwmon/hwmon0/temp2_label": "Core 0\n",
        "sys/class/hwmon/hwmon1/name": "acpitz\n",
        "sys/class/hwmon/hwmon1/temp1_input": "27800\n",
        "sys/class/hwmon/hwmon2/name": "nvme\n",
        "sys/class/hwmon/hwmon2/temp1_input": "40000\n",
        "sys/class/hwmon/hwmon2/temp1_label": "Composite\n",
    }
    sample = probes(write(tmp_path, files), pattern="coretemp").read()
    assert sample.cpu_temperature == 60.0
    assert sample.temperature_names == (
        "coretemp_Package id 0",
        "coretemp_Core 0",
        "acpitz_temp1",
        "nvme_Composite",
    )
    assert sample.temperatures == (60.0, 58.0, 27.8, 40.0)


def test_thermal_zones_and_hwmon_sensors_are_listed_together(tmp_path):
    files = {
        "sys/class/thermal/thermal_zone0/type": "acpitz\n",
        "sys/class/thermal/thermal_zone0/temp": "30000\n",
        "sys/class/hwmon/hwmon0/name": "coretemp\n",
        "sys/class/hwmon/hwmon0/temp1_input": "50000\n",
    }
    sample = probes(write(tmp_path, files), pattern="coretemp").read()
    assert sample.temperature_names == ("acpitz", "coretemp_temp1")


def test_sensors_are_listed_in_number_order_not_text_order(tmp_path):
    files = {}
    for number in (2, 10, 1):
        files[f"sys/class/thermal/thermal_zone{number}/type"] = f"zone{number}\n"
        files[f"sys/class/thermal/thermal_zone{number}/temp"] = f"{number}000\n"
    sample = probes(write(tmp_path, files)).read()
    assert sample.temperature_names == ("zone1", "zone2", "zone10")


def test_a_computer_with_nothing_readable_gives_nan_and_empty_lists(tmp_path):
    sample = probes(tmp_path).read()
    assert math.isnan(sample.cpu_temperature)
    assert (sample.temperature_names, sample.temperatures) == ((), ())
    assert all(
        math.isnan(value)
        for value in (sample.cpu_frequency, sample.load_1m, sample.memory_used, sample.uptime)
    )
    assert sample.throttle is None
    assert (sample.voltage_names, sample.voltages) == ((), ())


def test_a_cpu_pattern_that_matches_no_sensor_gives_nan_but_keeps_the_temperatures(pi5):
    sample = probes(pi5, pattern="coretemp").read()
    assert math.isnan(sample.cpu_temperature)
    assert sample.temperatures == (51.5,)


def test_a_temperature_that_is_not_a_number_is_left_out(tmp_path):
    files = {
        "sys/class/thermal/thermal_zone0/type": "cpu-thermal\n",
        "sys/class/thermal/thermal_zone0/temp": "garbage\n",
        "sys/class/thermal/thermal_zone1/type": "gpu\n",
        "sys/class/thermal/thermal_zone1/temp": "40000\n",
    }
    sample = probes(write(tmp_path, files)).read()
    assert sample.temperature_names == ("gpu",)


def test_a_sensor_without_a_type_file_is_named_by_its_folder(tmp_path):
    files = {"sys/class/thermal/thermal_zone3/temp": "41000\n"}
    assert probes(write(tmp_path, files)).read().temperature_names == ("thermal_zone3",)


def test_a_meminfo_without_the_numbers_gives_nan(tmp_path):
    sample = probes(write(tmp_path, {"proc/meminfo": "Buffers: 5 kB\n"})).read()
    assert math.isnan(sample.memory_used)


def test_a_loadavg_that_is_not_a_number_gives_nan(tmp_path):
    assert math.isnan(probes(write(tmp_path, {"proc/loadavg": "x y z"})).read().load_1m)


@pytest.mark.parametrize(
    "value, under_voltage, throttled, under_voltage_since_boot, throttled_since_boot",
    [
        (0x0, False, False, False, False),
        (0x1, True, False, False, False),
        (0x4, False, True, False, False),
        (0x10000, False, False, True, False),
        (0x40000, False, False, False, True),
        (0x50005, True, True, True, True),
        (0x2, False, False, False, False),  # ARM frequency capped: not one of the four
        (0x8, False, False, False, False),  # soft temperature limit: not one of the four
    ],
)
def test_each_throttle_bit_is_decoded(
    value, under_voltage, throttled, under_voltage_since_boot, throttled_since_boot
):
    flags = ThrottleFlags.from_bits(value)
    assert (
        flags.under_voltage,
        flags.throttled,
        flags.under_voltage_since_boot,
        flags.throttled_since_boot,
    ) == (under_voltage, throttled, under_voltage_since_boot, throttled_since_boot)


def test_vcgencmd_output_is_parsed_into_the_flags(tmp_path):
    command = FakeCommand({("vcgencmd", "get_throttled"): "throttled=0x50005\n"})
    sample = probes(tmp_path, command).read()
    assert sample.throttle == ThrottleFlags(True, True, True, True)


def test_the_command_is_asked_with_the_timeout_of_the_settings(tmp_path):
    command = FakeCommand({("vcgencmd", "get_throttled"): "throttled=0x0\n"})
    probes(tmp_path, command, timeout=1.5).read()
    assert (("vcgencmd", "get_throttled"), 1.5) in command.asked


def test_output_that_is_not_a_flag_value_is_treated_as_missing(tmp_path):
    command = FakeCommand({("vcgencmd", "get_throttled"): "error: not supported\n"})
    assert probes(tmp_path, command).read().throttle is None


def test_the_firmware_file_answers_when_the_command_is_missing(tmp_path, monkeypatch):
    monkeypatch.setattr(probes_module, "FIRMWARE_FLAGS", FIRMWARE_FILE)
    root = write(tmp_path, {FIRMWARE_FILE: "0x10000\n"})
    sample = probes(root).read()
    assert sample.throttle == ThrottleFlags(False, False, True, False)


def test_the_pi_5_supply_voltages_are_listed_by_name(tmp_path):
    command = FakeCommand({("vcgencmd", "pmic_read_adc"): PMIC})
    sample = probes(tmp_path, command).read()
    assert sample.voltage_names == ("3V3_SYS_V", "EXT5V_V")
    assert sample.voltages == (3.29604, 5.06654)


def test_an_older_pi_gives_the_core_voltage_when_it_has_no_pmic(tmp_path):
    command = FakeCommand({("vcgencmd", "measure_volts", "core"): "volt=0.8800V\n"})
    sample = probes(tmp_path, command).read()
    assert (sample.voltage_names, sample.voltages) == (("core",), (0.88,))


def test_pmic_output_with_no_voltage_lines_falls_back_to_the_core_voltage(tmp_path):
    command = FakeCommand(
        {
            ("vcgencmd", "pmic_read_adc"): "   3V7_WL_SW_A current(0)=0.004A\n",
            ("vcgencmd", "measure_volts", "core"): "volt=0.9V\n",
        }
    )
    assert probes(tmp_path, command).read().voltage_names == ("core",)


def test_a_computer_without_vcgencmd_has_no_voltages(tmp_path):
    assert probes(tmp_path).read().voltages == ()


def test_the_system_command_returns_the_output_of_a_command_that_works():
    text = SystemCommand().run([sys.executable, "-c", "print('hello')"], 10.0)
    assert text == "hello\n"


def test_the_system_command_returns_none_for_a_command_that_does_not_exist():
    assert SystemCommand().run(["no_such_command_for_rover_health"], 2.0) is None


def test_the_system_command_returns_none_for_a_command_that_fails():
    assert SystemCommand().run([sys.executable, "-c", "raise SystemExit(3)"], 10.0) is None


def test_the_system_command_returns_none_when_the_command_takes_too_long():
    assert SystemCommand().run([sys.executable, "-c", "import time; time.sleep(5)"], 0.3) is None


@pytest.mark.parametrize("timeout", [0.0, -1.0, math.nan])
def test_settings_with_a_timeout_that_is_not_above_zero_are_refused(timeout):
    with pytest.raises(ValueError, match="command_timeout"):
        ProbeSettings(cpu_pattern="cpu", command_timeout=timeout)


def test_settings_with_a_pattern_that_is_not_a_regular_expression_are_refused():
    with pytest.raises(ValueError, match="cpu_pattern"):
        ProbeSettings(cpu_pattern="(", command_timeout=1.0)
