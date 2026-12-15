"""Shared by the packet tests: the settings of the real packet and a way to write a line.

The names, kinds and scales repeat configs/health/power_box.yaml on purpose: a test writes its
expected values as literals.
"""

from functools import reduce

from rover_health.power_box.packet import PacketSettings

INTEGERS = (
    "sequence",
    "uptime",
    "wifi_rssi",
    "buzzer_alarm",
    "cycles",
    "charge_mos",
    "discharge_mos",
)
NAMES = (
    "sequence",
    "uptime",
    "wifi_rssi",
    "buzzer_alarm",
    "bms_age",
    "current_sensor_volts",
    "battery_volts",
    "box_temperature",
    "box_humidity",
    "pack_voltage",
    "pack_current",
    "soc",
    "remaining_capacity",
    "cycles",
    "charge_mos",
    "discharge_mos",
    "bms_temperature_max",
    "bms_temperature_min",
    "cell_voltage_1",
    "cell_voltage_2",
    "cell_voltage_3",
    "cell_voltage_4",
    "cell_voltage_5",
    "cell_voltage_6",
)
# the numbers of one good packet, in the order of NAMES
GOOD = (
    "42,3600,-61,0,0.4,2.512,24.6,27.0,55.0,24.7,3.2,87.5,17.5,12,1,1,31,29,"
    "4.11,4.12,4.10,4.11,4.12,4.11"
)


def settings(**changes):
    """The settings of the real packet, with the keyword arguments changed."""
    values = {
        "prefix": "PB",
        "version": 1,
        "separator": ",",
        "marker": "*",
        "names": NAMES,
        "kinds": tuple("int" if name in INTEGERS else "float" for name in NAMES),
        "scales": tuple(0.01 if name == "soc" else 1.0 for name in NAMES),
        "alarm_codes": (0, 1, 2),
        "maximum_length": 300,
        "cell_count": 6,
    }
    values.update(changes)
    return PacketSettings.of(**values)


def checksum(body):
    """The two hex digits the ESP32 puts after the marker: the XOR of every byte of body."""
    return f"{reduce(lambda total, byte: total ^ byte, body.encode('ascii'), 0):02X}"


def line(body=f"PB1,{GOOD}", ending=""):
    """A datagram for body: the body, the marker, its checksum and an optional line ending."""
    return f"{body}*{checksum(body)}{ending}".encode("ascii")


def numbers(**changes):
    """GOOD with some fields replaced, by name, as text."""
    fields = dict(zip(NAMES, GOOD.split(","), strict=True))
    fields.update({name: str(value) for name, value in changes.items()})
    return ",".join(fields[name] for name in NAMES)
