"""A fake machine for the collectors of can_supervisor: command outputs and files as plain data."""

import json


class FakeRunner:
    """Answers run(argv) from a table {command text: (code, output)}.

    A command missing from the table raises FileNotFoundError, as a program that is not installed
    does. `calls` lists the commands run.
    """

    def __init__(self, answers=None):
        self.answers = dict(answers or {})
        self.calls = []

    def run(self, argv, timeout):
        text = " ".join(argv)
        self.calls.append(text)
        if text not in self.answers:
            raise FileNotFoundError(argv[0])
        result = self.answers[text]
        if isinstance(result, Exception):
            raise result
        return result


class FakeFiles:
    """Reads files from a dict {path: text}; a missing path raises FileNotFoundError."""

    def __init__(self, files=None):
        self.files = dict(files or {})

    def read(self, path):
        if path not in self.files:
            raise FileNotFoundError(path)
        return self.files[path]


def ip_output(
    state="ERROR-ACTIVE",
    bitrate=500000,
    restart_ms=100,
    txqlen=4,
    flags=("NOARP", "UP", "LOWER_UP"),
    **counts,
):
    """What `ip -json -details -statistics link show can0` prints, with these values."""
    xstats = {
        "restarts": 0,
        "bus_error": 0,
        "arbitration_lost": 0,
        "error_warning": 0,
        "error_passive": 0,
        "bus_off": 0,
    }
    xstats.update({k: v for k, v in counts.items() if k in xstats})
    return json.dumps(
        [
            {
                "ifname": "can0",
                "flags": list(flags),
                "operstate": "UP",
                "txqlen": txqlen,
                "linkinfo": {
                    "info_kind": "can",
                    "info_data": {
                        "state": state,
                        "berr_counter": {
                            "tx": counts.get("berr_tx", 0),
                            "rx": counts.get("berr_rx", 0),
                        },
                        "restart_ms": restart_ms,
                        "bittiming": {"bitrate": bitrate, "sample_point": "0.875"},
                    },
                    "info_xstats": xstats,
                },
                "stats64": {
                    "rx": {"packets": 125, "errors": 0, "dropped": 2},
                    "tx": {"packets": 100, "errors": 0, "dropped": 0},
                },
            }
        ]
    )
