"""Builders of the readings the can_supervisor rules judge, for its unit tests."""

from rover_can_supervisor.status.readings import BoardReading, BusReading, HealthReading


def board(name, state="healthy", **given):
    """A board of one health report: healthy for 10 s, at 50 Hz."""
    values = {
        "node_id": 1,
        "reason": "",
        "in_state": 10.0,
        "rx_rate": 50.0,
        "last_age": 0.01,
        "heartbeat_delay": 0.002,
        "restarts_recent": 0,
    }
    return BoardReading(name=name, state=state, **{**values, **given})


def health(*boards, **given):
    """One CanHealth: connected, bus ok, the driver's diagnostics arriving."""
    values = {
        "connected": True,
        "bus_state": "ok",
        "bus_load": 0.1,
        "driver_alive": True,
        "driver_status": "ok",
        "unknown_ids": 0,
        "error_frames": 0,
    }
    return HealthReading(boards=tuple(boards), **{**values, **given})


def bus(name="can0", boards=(), **given):
    """A bus whose driver is active and whose manager answers, expecting these boards."""
    values = {
        "interface": name,
        "driver_state": "active",
        "manager": "alive",
        "health": health(*(board(b) for b in boards)),
        "boards": tuple(boards),
    }
    return BusReading(bus=name, **{**values, **given})
