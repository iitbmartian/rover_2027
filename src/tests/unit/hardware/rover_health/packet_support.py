"""Shared by the packet tests: the settings of the real packet and a way to write a line.

The names, kinds and scales repeat configs/health/power_box.yaml on purpose: a test writes its
expected values as literals.
"""

from functools import reduce

from rover_health.power_box.packet import PacketSettings

INTEGERS = ("sequence", "uptime", "wifi_rssi", "buzzer_alarm")
NAMES = (
    "sequence",
    "uptime",
    "wifi_rssi",
    "buzzer_alarm",
    "current_sensor_volts",
    "battery_volts",
    "box_temperature",
    "box_humidity",
)
# the numbers of one good packet, in the order of NAMES
GOOD = "42,3600,-61,0,2.512,24.6,27.0,55.0"


def settings(**changes):
    """The settings of the real packet, with the keyword arguments changed."""
    values = {
        "prefix": "PB",
        "version": 2,
        "separator": ",",
        "marker": "*",
        "names": NAMES,
        "kinds": tuple("int" if name in INTEGERS else "float" for name in NAMES),
        "scales": tuple(1.0 for _ in NAMES),
        "alarm_codes": (0, 1),
        "maximum_length": 300,
    }
    values.update(changes)
    return PacketSettings.of(**values)


def checksum(body):
    """The two hex digits the ESP32 puts after the marker: the XOR of every byte of body."""
    return f"{reduce(lambda total, byte: total ^ byte, body.encode('ascii'), 0):02X}"


def line(body=f"PB2,{GOOD}", ending=""):
    """A datagram for body: the body, the marker, its checksum and an optional line ending."""
    return f"{body}*{checksum(body)}{ending}".encode("ascii")


def numbers(**changes):
    """GOOD with some fields replaced, by name, as text."""
    fields = dict(zip(NAMES, GOOD.split(","), strict=True))
    fields.update({name: str(value) for name, value in changes.items()})
    return ",".join(fields[name] for name in NAMES)
