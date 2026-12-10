"""Made up results of runs, for the tests of the report, the session and the window."""

import math

ALL_GOOD = ("ekf", "ukf")


def errors(rms):
    return {
        "finite": True, "messages": 100, "rms": rms, "final": 2 * rms, "max": 3 * rms,
        "percent_of_path": 5.0, "yaw_rms_deg": 1.0, "yaw_final_deg": 2.0, "speed_rms": 0.02,
        "rate_hz": 50.0, "cpu_percent": 3.0, "cpu_ms_per_s": 30.0, "memory_mb": 60.0,
        "first_nan_s": None,
    }  # fmt: skip


def result(setup="wheels", repeat=1, world="empty_world", **filters):
    filters = filters or {name: errors(0.2) for name in ALL_GOOD}
    truth = [[t * 0.5, t * 0.2, 0.0, 0.0] for t in range(20)]
    paths = {"truth": truth}
    for name, e in filters.items():
        off = e["rms"] if e and e["finite"] else math.nan
        paths[name] = [] if math.isnan(off) else [[t, x, y + off, w] for t, x, y, w in truth]
    return {
        "kind": "sim", "world": world, "setup": setup, "repeat": repeat,
        "algorithms": list(filters), "filters": filters, "paths": paths, "drive_s": 10.0,
        "wall_s": 70.0, "real_time_factor": 0.9, "path_length": 3.8, "max_away": 3.8,
        "gps": None,
    }  # fmt: skip
