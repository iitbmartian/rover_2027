"""The Pi's supply and temperature, from its firmware: a supply dip resets boards."""

from rover_can_supervisor.status.readings import Report, SystemReading, worst

BITS = (  # (bit, key, said while it is set)
    (0, "under_voltage_now", "under-voltage now"),
    (1, "frequency_capped_now", "frequency capped now"),
    (2, "throttled_now", "throttled now"),
    (3, "soft_temperature_limit_now", "soft temperature limit now"),
    (16, "under_voltage_since_boot", "under-voltage since boot"),
    (17, "frequency_capped_since_boot", "frequency was capped since boot"),
    (18, "throttled_since_boot", "throttled since boot"),
    (19, "soft_temperature_limit_since_boot", "soft temperature limit since boot"),
)
FIRMWARE_FILE = "/sys/devices/platform/soc/soc:firmware/get_throttled"
THERMAL_FILE = "/sys/class/thermal/thermal_zone0/temp"
NOT_A_PI = "n/a (no vcgencmd and no firmware file: not a Raspberry Pi)"


class PowerCollector:
    """Decodes `vcgencmd get_throttled` and reads the SoC temperature.

    Under-voltage now is an error, the other flags and a hot SoC are warnings. Where the machine is
    no
    Raspberry Pi the report is n/a and says so.

    Example:
        power = PowerCollector(CommandRunner(), DiskFiles(), temperature_warn=80.0, timeout=3.0)
        reading = power.collect()
        reading.under_voltage   # True: now or since boot
    """

    def __init__(self, runner, files, temperature_warn, timeout):
        self._runner = runner
        self._files = files
        self._temperature_warn = temperature_warn
        self._timeout = timeout

    def collect(self):
        """The SystemReading now."""
        flags = self._flags()
        temperature = self._temperature()
        if flags is None and temperature is None:
            return SystemReading(False, (Report("ok", "", {"power": NOT_A_PI}),))
        values, findings = self._decode(flags)
        values_t, findings_t = self._hot(temperature)
        values.update(values_t)
        findings += findings_t
        under_voltage = flags is not None and bool(flags & (1 | 1 << 16))
        report = Report(
            worst(level for level, _ in findings), "; ".join(words for _, words in findings), values
        )
        return SystemReading(under_voltage, (report,))

    @staticmethod
    def _decode(flags):
        """(values, findings) of the throttled bits; none without flags."""
        if flags is None:
            return {}, []
        values, findings = {"power_throttled": hex(flags)}, []
        for bit, key, words in BITS:
            on = bool(flags >> bit & 1)
            values[f"power_{key}"] = str(on).lower()
            if on:
                findings.append(("error" if bit == 0 else "warn", words))
        return values, findings

    def _hot(self, temperature):
        """(values, findings) of the SoC temperature; none without a reading."""
        if temperature is None:
            return {}, []
        values = {"soc_temperature": f"{temperature:.1f}"}
        if temperature < self._temperature_warn:
            return values, []
        limit = f"{self._temperature_warn:g}"
        return values, [("warn", f"soc temperature {temperature:.1f} C, warn at {limit} C")]

    def _flags(self):
        try:
            code, text = self._runner.run(["vcgencmd", "get_throttled"], self._timeout)
            if code == 0:
                return int(text.strip().split("=")[-1], 0)
        except (FileNotFoundError, TimeoutError, ValueError):
            pass
        try:
            return int(self._files.read(FIRMWARE_FILE).strip(), 0)
        except (FileNotFoundError, ValueError):
            return None

    def _temperature(self):
        try:
            code, text = self._runner.run(["vcgencmd", "measure_temp"], self._timeout)
            if code == 0:
                return float(text.strip().split("=")[-1].removesuffix("'C"))
        except (FileNotFoundError, TimeoutError, ValueError):
            pass
        try:
            return int(self._files.read(THERMAL_FILE).strip()) / 1000.0
        except (FileNotFoundError, ValueError):
            return None
