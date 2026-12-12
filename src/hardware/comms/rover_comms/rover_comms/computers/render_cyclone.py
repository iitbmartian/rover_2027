"""Write the Cyclone DDS settings and the ROS environment of one computer from config/site.yaml.

All computers share one subnet, so DDS must not rely on multicast: each lists only the computers of
its own site as unicast peers, and each site has its own domain id. DDS then never crosses the
radio; only the bridge does.

usage: render_cyclone.py <host> --site FILE --env-in FILE [--out-dir DIR]
"""

import argparse
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

try:
    from rover_comms.computers import site_config
except ImportError:  # run by path under sudo: the module is installed next to this script
    import site_config


def cyclone_xml(data, host):
    _, site, entry = site_config.find(data, host)
    root = ET.Element("CycloneDDS")
    dom = ET.SubElement(root, "Domain", Id="any")
    gen = ET.SubElement(dom, "General")
    interfaces = ET.SubElement(gen, "Interfaces")
    ET.SubElement(interfaces, "NetworkInterface", name=site_config.interface(data, host))
    ET.SubElement(gen, "AllowMulticast").text = "false"
    ET.SubElement(gen, "MaxMessageSize").text = "65500B"
    disc = ET.SubElement(dom, "Discovery")
    ET.SubElement(disc, "ParticipantIndex").text = "auto"
    ET.SubElement(disc, "MaxAutoParticipantIndex").text = str(data.get("max_participants", 60))
    peers = ET.SubElement(disc, "Peers")
    ET.SubElement(peers, "Peer", address="localhost")
    for other in site["hosts"].values():
        if other["ip"] != entry["ip"]:
            ET.SubElement(peers, "Peer", address=other["ip"])
    internal = ET.SubElement(dom, "Internal")
    ET.SubElement(internal, "SocketReceiveBufferSize", min="10MB")
    ET.SubElement(ET.SubElement(internal, "Watermarks"), "WhcHigh").text = "500kB"
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def ros_env(template, data, host):
    """config/ros.env.in with this computer's domain and name."""
    for key in ("@DOMAIN@", "@HOST@"):
        if template.count(key) != 1:
            raise ValueError(f"the ros.env template must hold {key} once")
    _, site, _ = site_config.find(data, host)
    return template.replace("@DOMAIN@", str(site["domain"])).replace("@HOST@", host)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("host")
    parser.add_argument("--site", required=True)
    parser.add_argument("--env-in", required=True, help="config/ros.env.in")
    parser.add_argument("--out-dir", help="write cyclonedds.xml and ros.env here, else print")
    args = parser.parse_args(argv)
    try:
        data = site_config.load(args.site)
        xml = cyclone_xml(data, args.host)
        env = ros_env(Path(args.env_in).read_text(), data, args.host)
    except (ValueError, KeyError, OSError) as error:
        sys.exit(f"render_cyclone: {error}")
    for warning in site_config.check(data):
        print(f"render_cyclone: warning: {warning}", file=sys.stderr)
    if not args.out_dir:
        sys.stdout.write(xml + "\n" + env)
        return
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "cyclonedds.xml").write_text(xml)
    (out / "ros.env").write_text(env)


if __name__ == "__main__":
    main()
