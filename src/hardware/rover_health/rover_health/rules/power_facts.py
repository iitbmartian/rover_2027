"""What the power verdict judges: its limits and the facts of the readings. Plain Python, no ROS."""

from dataclasses import dataclass

from rover_health.rules.limit_band import LimitBand


@dataclass(frozen=True)
class PowerLimits:
    """The bands and timeouts of configs/health/limits.yaml.

    Example:
        PowerLimits.read(node_parameter_reader)
    """

    voltage: LimitBand  # V, low is bad
    soc: LimitBand  # 0 to 1, low is bad
    cell_gap: LimitBand  # V
    cell_temperature: LimitBand  # degC
    box_temperature: LimitBand  # degC
    humidity: LimitBand  # %RH
    packet_timeout: float  # s without a packet from the box
    bms_timeout: float  # s without a BMS frame at the ESP32
    bms_start_grace: float  # s of ESP32 uptime in which a BMS never heard is not yet silent

    @classmethod
    def read(cls, read):
        """The limits from parameters, by name; `read` gives a value by name."""
        return cls(
            voltage=LimitBand.read(read, "voltage", low=True),
            soc=LimitBand.read(read, "soc", low=True),
            cell_gap=LimitBand.read(read, "cell_gap", has_error=False),
            cell_temperature=LimitBand.read(read, "cell_temperature"),
            box_temperature=LimitBand.read(read, "box_temperature"),
            humidity=LimitBand.read(read, "humidity", has_error=False),
            packet_timeout=float(read("packet_timeout")),
            bms_timeout=float(read("bms_timeout")),
            bms_start_grace=float(read("bms_start_grace")),
        )


@dataclass(frozen=True)
class BatteryFacts:
    """The numbers of a BatteryReadings message that the verdict needs."""

    voltage: float  # V
    current: float  # A, positive while discharging
    soc: float  # 0 to 1
    cell_voltages: tuple  # V
    cell_temperatures: tuple  # degC
    charge_mos: int  # 1 on, 0 off, -1 not known
    discharge_mos: int
    bms_age: float  # s since the ESP32 last heard the BMS, -1 never


@dataclass(frozen=True)
class BoxFacts:
    """The numbers of a PowerBoxReadings message that the verdict needs."""

    temperature: float  # degC
    humidity: float  # %RH
    uptime: float  # s of the ESP32
    buzzer_alarm: int  # 0 off, 1 under voltage, 2 BMS silent
    wifi_rssi: int  # dBm
    link_loss: float  # 0 to 1


@dataclass(frozen=True)
class PowerFacts:
    """The latest battery and box readings (None before the first) and the packet age in s."""

    battery: BatteryFacts | None
    box: BoxFacts | None
    age: float  # s since the packet arrived, infinite when none did
