"""Write one bridge configuration (JSON, which JSON5 reads) from config/link.yaml.

Both sides come from the same list, so their allow lists cannot drift apart.

usage: render_bridge.py <rover|base> [--link FILE] [--out FILE]
"""

import argparse
import json
import re
import sys
from pathlib import Path

import yaml

SIDES = ("rover", "base")
TOPIC_KEYS = {"name", "from", "priority", "express", "max_hz"}


def load(path):
    data = yaml.safe_load(Path(path).read_text())
    check(data)
    return data


def check(data):
    """Raise ValueError for a link file that would give a wrong or unsafe configuration."""
    seen = set()
    for t in data.get("topics", []):
        unknown = set(t) - TOPIC_KEYS
        if unknown:
            raise ValueError(f"topic {t.get('name')}: unknown keys {sorted(unknown)}")
        if t.get("from") not in SIDES:
            raise ValueError(f"topic {t.get('name')}: from must be rover or base")
        if not str(t.get("name", "")).startswith("/") or t["name"] in seen:
            raise ValueError(f"topic name {t.get('name')!r} must start with / and appear once")
        seen.add(t["name"])
        if not 1 <= int(t.get("priority", 5)) <= 7:
            raise ValueError(f"topic {t['name']}: priority is 1 to 7")
        if "max_hz" in t and not float(t["max_hz"]) > 0:
            raise ValueError(f"topic {t['name']}: max_hz must be above 0")
    for s in data.get("services", []):
        if s.get("server") not in SIDES or not str(s.get("name", "")).startswith("/"):
            raise ValueError(
                f"service {s.get('name')!r}: needs a name with / and server rover or base"
            )


def anchored(name):
    """The pattern for a whole name. Priority and rate patterns match anywhere otherwise."""
    return f"^{re.escape(name)}$"


def render(data, side):
    link = data["link"]
    other = "base" if side == "rover" else "rover"
    topics = data.get("topics", [])
    own = [t for t in topics if t["from"] == side]  # published here, sent out
    incoming = [t for t in topics if t["from"] == other]
    services = data.get("services", [])
    allow = {
        "publishers": [t["name"] for t in own],
        "subscribers": [t["name"] for t in incoming],
        "service_servers": [s["name"] for s in services if s["server"] == side],
        "service_clients": [s["name"] for s in services if s["server"] != side],
    }
    ros2dds = {
        "allow": {k: v for k, v in allow.items() if v},
        "reliable_routes_blocking": bool(link.get("reliable_routes_blocking", False)),
        "pub_priorities": [
            f"{anchored(t['name'])}={int(t.get('priority', 5))}"
            + (":express" if t.get("express") else "")
            for t in own
        ],
        "pub_max_frequencies": [
            f"{anchored(t['name'])}={t['max_hz']}" for t in own if "max_hz" in t
        ],
    }
    port = int(link.get("port", 7447))
    tls = bool(link.get("tls", False))
    config = {
        "mode": "router",
        "scouting": {"multicast": {"enabled": False}},
        "plugins": {"ros2dds": ros2dds},
    }
    if side == "rover":
        config["listen"] = {"endpoints": [f"{'tls' if tls else 'tcp'}/0.0.0.0:{port}"]}
    else:
        config["connect"] = {"endpoints": [f"{'tls' if tls else 'tcp'}/{link['rover_ip']}:{port}"]}
    if tls:
        d = link.get("cert_dir", "/etc/rover")
        key = "listen" if side == "rover" else "connect"
        config["transport"] = {
            "link": {
                "tls": {
                    "root_ca_certificate": f"{d}/ca.pem",
                    "enable_mtls": True,
                    f"{key}_private_key": f"{d}/{side}.key",
                    f"{key}_certificate": f"{d}/{side}.pem",
                }
            }
        }
    return config


def default_link():
    from ament_index_python.packages import (
        get_package_share_directory,
    )  # only when no file is given

    return Path(get_package_share_directory("rover_comms")) / "config" / "link.yaml"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("side", choices=SIDES)
    parser.add_argument("--link", help="default: config/link.yaml of the installed package")
    parser.add_argument("--out", default="-")
    args = parser.parse_args(argv)
    try:
        text = json.dumps(render(load(args.link or default_link()), args.side), indent=2) + "\n"
    except (ValueError, KeyError, OSError, yaml.YAMLError) as error:
        sys.exit(f"render_bridge: {error}")
    if args.out == "-":
        sys.stdout.write(text)
    else:
        Path(args.out).write_text(text)


if __name__ == "__main__":
    main()
