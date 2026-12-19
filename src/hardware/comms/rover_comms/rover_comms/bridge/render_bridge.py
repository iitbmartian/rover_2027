"""Write one bridge configuration (JSON, which JSON5 reads) from link.yaml and site.yaml.

Both sides come from the same list, so their allow lists cannot drift apart. link.yaml says what
crosses and how, site.yaml where the two gateways are and which DDS domain each side uses.

usage: render_bridge.py <rover|base> --link FILE --site FILE [--out FILE [--require-keys]]
"""

import argparse
import json
import re
import sys
from pathlib import Path

import yaml

try:
    from rover_comms.computers import site_config
except ImportError:  # run by path under sudo: the module is installed next to this script
    # with --symlink-install Python searches beside the link target: name the folder of the link
    sys.path.insert(0, str(Path(__file__).parent))
    import site_config

SIDES = site_config.SITES
TOPIC_KEYS = {"name", "from", "priority", "express", "max_hz"}
LANE_KEYS = {"name", "port", "prio", "dscp"}
PRIORITIES = range(1, 8)  # zenoh: 1 real time (highest) to 7 background
SERVED = {"services": "service", "actions": "action"}  # link.yaml key -> bridge allow prefix


def load(path):
    data = yaml.safe_load(Path(path).read_text())
    check(data)
    return data


def prio_range(text):
    """'1-3' -> range(1, 4)."""
    match = re.fullmatch(r"([1-7])-([1-7])", str(text))
    if not match or int(match[1]) > int(match[2]):
        raise ValueError(f"lane prio {text!r} must be a range like 1-3 within 1 to 7")
    return range(int(match[1]), int(match[2]) + 1)


def check_lanes(lanes):
    """Every priority on exactly one lane, so no topic is left without a connection."""
    covered, ports = [], set()
    for lane in lanes:
        unknown = set(lane) - LANE_KEYS
        if unknown:
            raise ValueError(f"lane {lane.get('name')}: unknown keys {sorted(unknown)}")
        if lane["port"] in ports:
            raise ValueError(f"lane {lane['name']}: port {lane['port']} is used twice")
        ports.add(lane["port"])
        covered += prio_range(lane["prio"])
        dscp = int(lane.get("dscp", 0))
        if not 0 <= dscp <= 0xFC or dscp % 4:  # the IP TOS byte, its two low (ECN) bits clear
            raise ValueError(f"lane {lane['name']}: dscp is a TOS byte such as 0xB8 (EF)")
    if sorted(covered) != list(PRIORITIES):
        raise ValueError(
            f"lanes must cover priorities 1 to 7 once each, they cover {sorted(covered)}"
        )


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
        if int(t.get("priority", 5)) not in PRIORITIES:
            raise ValueError(f"topic {t['name']}: priority is 1 to 7")
        if "max_hz" in t and not float(t["max_hz"]) > 0:
            raise ValueError(f"topic {t['name']}: max_hz must be above 0")
    for kind in SERVED:
        for s in data.get(kind, []):
            if s.get("server") not in SIDES or not str(s.get("name", "")).startswith("/"):
                raise ValueError(
                    f"{kind} {s.get('name')!r}: needs a name with / and server rover or base"
                )
    link = data.get("link", {})
    if link.get("lanes"):
        check_lanes(link["lanes"])
    if "lease_ms" in link and not int(link["lease_ms"]) > 0:
        raise ValueError("lease_ms must be above 0")


def anchored(name):
    """The pattern for a whole name. Priority and rate patterns match anywhere otherwise."""
    return f"^{re.escape(name)}$"


def lanes(link):
    """The lanes of the link; one plain lane on link.port when none are listed."""
    return link.get("lanes") or [{"name": "link", "port": int(link.get("port", 7447))}]


def endpoint(link, lane, address):
    """tcp/1.2.3.4:7447?prio=1-3#dscp=0xb8: metadata after ?, link settings after #."""
    text = f"{'tls' if link.get('tls') else 'tcp'}/{address}:{int(lane['port'])}"
    if "prio" in lane:
        text += f"?prio={lane['prio']}"
    if lane.get("dscp"):
        text += f"#dscp={int(lane['dscp']):#04x}"
    return text


def ros2dds_plugin(data, side, domain):
    other = "base" if side == "rover" else "rover"
    topics = data.get("topics", [])
    own = [t for t in topics if t["from"] == side]  # published here, sent out
    incoming = [t for t in topics if t["from"] == other]
    allow = {
        "publishers": [t["name"] for t in own],
        "subscribers": [t["name"] for t in incoming],
    }
    for key, kind in SERVED.items():
        served = data.get(key, [])
        allow[f"{kind}_servers"] = [s["name"] for s in served if s["server"] == side]
        allow[f"{kind}_clients"] = [s["name"] for s in served if s["server"] != side]
    return {
        # ROS_DOMAIN_ID in the environment wins over this (bridge 1.10.2): ros.env holds the same id
        "domain": domain,
        "allow": {k: v for k, v in allow.items() if v},
        "reliable_routes_blocking": bool(data["link"].get("reliable_routes_blocking", False)),
        "pub_priorities": [
            f"{anchored(t['name'])}={int(t.get('priority', 5))}"
            + (":express" if t.get("express") else "")
            for t in own
        ],
        "pub_max_frequencies": [
            f"{anchored(t['name'])}={t['max_hz']}" for t in own if "max_hz" in t
        ],
    }


def key_files(config):
    """{setting: path} of the certificates and the key a configuration reads; empty without TLS."""
    tls = config["transport"].get("link", {}).get("tls", {})
    return {name: value for name, value in tls.items() if isinstance(value, str)}


def render(data, site, side):
    # a site file may set tls for itself: a bench has no keys
    link = {**data["link"], **({"tls": site["tls"]} if "tls" in site else {})}
    domain = site["sites"][side]["domain"]
    rover_ip = site_config.gateway(site, "rover")[1]["ip"]
    config = {
        "mode": "router",
        "scouting": {"multicast": {"enabled": False}},
        "plugins": {"ros2dds": ros2dds_plugin(data, side, domain)},
    }
    unicast = {"max_links": len(lanes(link))}
    transport = {"unicast": unicast, "link": {}}
    if "lease_ms" in link:
        transport["link"]["tx"] = {"lease": int(link["lease_ms"])}
    if side == "rover":
        config["listen"] = {"endpoints": [endpoint(link, ln, "0.0.0.0") for ln in lanes(link)]}
    else:
        config["connect"] = {"endpoints": [endpoint(link, ln, rover_ip) for ln in lanes(link)]}
        # a router listens on 7447 when nothing is said, an open port nobody needs on the base
        config["listen"] = {"endpoints": []}
    if link.get("tls"):
        d = link.get("cert_dir", "/etc/rover")
        key = "listen" if side == "rover" else "connect"
        transport["link"]["tls"] = {
            "root_ca_certificate": f"{d}/ca.pem",
            "enable_mtls": True,
            f"{key}_private_key": f"{d}/{side}.key",
            f"{key}_certificate": f"{d}/{side}.pem",
        }
    if not transport["link"]:
        del transport["link"]
    config["transport"] = transport
    return config


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("side", choices=SIDES)
    parser.add_argument("--link", required=True, help="configs/comms/link.yaml")
    parser.add_argument("--site", required=True, help="configs/comms/site.yaml")
    parser.add_argument("--out", default="-")
    parser.add_argument(
        "--require-keys",
        action="store_true",
        help="stop when a TLS file is missing, else print the TLS files",
    )
    args = parser.parse_args(argv)
    if args.require_keys and args.out == "-":
        parser.error("--require-keys needs --out")
    try:
        config = render(load(args.link), site_config.load(args.site), args.side)
        text = json.dumps(config, indent=2) + "\n"
    except (ValueError, KeyError, OSError, yaml.YAMLError) as error:
        sys.exit(f"render_bridge: {error}")
    if args.require_keys:
        files = key_files(config)
        missing = [path for path in files.values() if not Path(path).is_file()]
        if missing:
            sys.exit(
                f"render_bridge: TLS is on and these are missing: {', '.join(missing)}. "
                "Make them with make_certs.sh and copy them there first (README)"
            )
        print("".join(f"{path}\n" for path in files.values()), end="")
    if args.out == "-":
        sys.stdout.write(text)
    else:
        Path(args.out).write_text(text)


if __name__ == "__main__":
    main()
