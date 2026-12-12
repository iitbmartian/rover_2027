"""Which computers exist, on which site, and what each runs: config/site.yaml, loaded and checked.

Plain Python and yaml only, because the installer runs the renderers by path under sudo.
Not named site.py: that would shadow the standard library module of the same name.

usage: site_config.py --site FILE role <host>    prints "<site> gateway" or "<site> member"
       site_config.py --site FILE ips <site>     the addresses of the site's computers
"""

import argparse
import ipaddress
import sys
from pathlib import Path

import yaml

SITES = ("rover", "base")
# node -> (site it must run on, only on that site's gateway)
NODES = {
    "link_heartbeat": ("base", False),  # on the operator PC: its silence means the driver is gone
    "link_echo": ("base", True),
    "link_watchdog": ("rover", False),
    "bridge_supervisor": ("rover", True),  # restarts the bridge service of its own computer
    "link_probe": ("rover", False),
}
TOP_KEYS = {"network", "interface", "max_participants", "sites"}
SITE_KEYS = {"domain", "router", "hosts"}
HOST_KEYS = {"ip", "gateway", "interface", "nodes"}
# RTPS default port mapping (DDSI spec): port base, domain gain, participant gain, unicast offset
PB, DG, PG, D3 = 7400, 250, 2, 11


def load(path):
    """The checked site file. Raises ValueError for one that is wrong."""
    data = yaml.safe_load(Path(path).read_text())
    check(data)
    return data


def port_span(domain, max_participants):
    """Lowest and highest UDP port a domain uses for unicast discovery and data."""
    return PB + DG * domain, PB + DG * domain + PG * max_participants + D3


def _keys(what, given, allowed):
    unknown = set(given) - allowed
    if unknown:
        raise ValueError(f"{what}: unknown keys {sorted(unknown)}")


def _check_addresses(data):
    """Every address inside the network and used once. One router may serve both sites (a bench)."""
    net = ipaddress.ip_network(data["network"])
    owner, routers = {}, {}
    for name, site in data["sites"].items():
        routers.setdefault(site["router"], f"{name} router")
        for host, entry in site["hosts"].items():
            if host in owner.values():
                raise ValueError(f"host name {host} is used twice")
            if entry["ip"] in owner:
                raise ValueError(f"{entry['ip']} is used by both {owner[entry['ip']]} and {host}")
            owner[entry["ip"]] = host
    for ip, who in [*routers.items(), *owner.items()]:
        if ipaddress.ip_address(ip) not in net:
            raise ValueError(f"{who} {ip} is outside {net}")
    for ip, who in routers.items():
        if ip in owner:
            raise ValueError(f"{ip} is used by both the {who} and {owner[ip]}")


def _check_nodes(name, site):
    """Each node on a host of the site it belongs to, gateway-only nodes on the gateway."""
    for host, entry in site["hosts"].items():
        for node in entry.get("nodes", []):
            if node not in NODES:
                raise ValueError(f"{host}: unknown node {node}, known: {sorted(NODES)}")
            where, gateway_only = NODES[node]
            if where != name:
                raise ValueError(f"{host}: {node} runs on the {where} site, {host} is on {name}")
            if gateway_only and not entry.get("gateway"):
                raise ValueError(f"{host}: {node} runs only on the {name} gateway")


def check(data):
    """Raise ValueError for a site file that would leak DDS across the radio or clash.

    Returns warnings: things that work but are probably not meant.
    """
    _keys("site file", data, TOP_KEYS)
    if sorted(data.get("sites", {})) != sorted(SITES):
        raise ValueError(f"sites must be exactly {' and '.join(SITES)}")
    domains = {}
    for name, site in data["sites"].items():
        _keys(f"site {name}", site, SITE_KEYS)
        if site["domain"] in domains:
            other = domains[site["domain"]]
            raise ValueError(f"sites {other} and {name} share DDS domain {site['domain']}")
        domains[site["domain"]] = name
        for host, entry in site["hosts"].items():
            _keys(f"host {host}", entry, HOST_KEYS)
        gateways = [h for h, v in site["hosts"].items() if v.get("gateway")]
        if len(gateways) != 1:
            raise ValueError(f"site {name} needs exactly one gateway, has {len(gateways)}")
        _check_nodes(name, site)
    _check_addresses(data)
    spans = sorted((port_span(d, data.get("max_participants", 60)), s) for d, s in domains.items())
    for ((_, hi), a), ((lo, _), b) in zip(spans, spans[1:], strict=False):
        if hi >= lo:
            raise ValueError(
                f"UDP ports of sites {a} and {b} overlap: lower max_participants or move a domain"
            )
    beating = [h for h in data["sites"]["base"]["hosts"] if "link_heartbeat" in nodes(data, h)]
    if len(beating) > 1:
        return [f"link_heartbeat on {', '.join(beating)}: the rover drives on while one is alive"]
    return []


def find(data, host):
    """(site name, site, host entry) of a host."""
    for name, site in data["sites"].items():
        if host in site["hosts"]:
            return name, site, site["hosts"][host]
    raise ValueError(f"{host} is not in the site file")


def gateway(data, site_name):
    """(name, entry) of the site's gateway, the one computer that runs its bridge."""
    hosts = data["sites"][site_name]["hosts"]
    return next((h, v) for h, v in hosts.items() if v.get("gateway"))


def interface(data, host):
    return find(data, host)[2].get("interface", data["interface"])


def nodes(data, host):
    return list(find(data, host)[2].get("nodes", []))


def supervisor_peer(data):
    """What the supervisor pings: the base router, so no base PC can make the radio look down."""
    return data["sites"]["base"]["router"]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--site", required=True)
    parser.add_argument("what", choices=("role", "ips"))
    parser.add_argument("name", help="a host for role, a site for ips")
    args = parser.parse_args(argv)
    try:
        data = load(args.site)
        if args.what == "role":
            name, _, entry = find(data, args.name)
            print(name, "gateway" if entry.get("gateway") else "member")
        else:
            print(" ".join(h["ip"] for h in data["sites"][args.name]["hosts"].values()))
    except (ValueError, KeyError, OSError, yaml.YAMLError) as error:
        sys.exit(f"site_config: {error}")


if __name__ == "__main__":
    main()
