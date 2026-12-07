#!/usr/bin/env python3
"""Watch the ROS graph until interrupted and write what was seen to a JSON file.

usage: graph_watch.py --out FILE

run_layer.py --graph runs it beside each launch test, in the same ROS domain. A problem is a
publisher and a subscriber of one topic that cannot talk: different types, a best effort
publisher with a reliable subscriber, or a volatile publisher with a transient local subscriber.
"""

import argparse
import json
import signal
import sys
import time
from pathlib import Path

NAME = "graph_watch"


def incompatible(topic, publishers, subscribers):
    """Ends are (node, type, reliability, durability), the last two in lower case."""
    found = []
    for p_node, p_type, p_rel, p_dur in publishers:
        for s_node, s_type, s_rel, s_dur in subscribers:
            pair = f"{topic}: {p_node} -> {s_node}"
            if p_type != s_type:
                found.append(f"{pair}: type {p_type} and {s_type}")
            if p_rel == "best_effort" and s_rel == "reliable":
                found.append(f"{pair}: reliability, best effort cannot feed reliable")
            if p_dur == "volatile" and s_dur == "transient_local":
                found.append(f"{pair}: durability, volatile cannot feed transient local")
    return found


def ends(infos):
    return [
        (
            i.node_name,
            i.topic_type,
            i.qos_profile.reliability.name.lower(),
            i.qos_profile.durability.name.lower(),
        )
        for i in infos
        if i.node_name != NAME
    ]


def look(node, nodes, topics, problems):
    for topic, _ in node.get_topic_names_and_types():
        publishers = ends(node.get_publishers_info_by_topic(topic))
        subscribers = ends(node.get_subscriptions_info_by_topic(topic))
        known = [e for e in publishers + subscribers if not e[0].startswith("_")]
        if known:
            topics.add(topic)
            nodes.update(e[0] for e in known)
        problems.update(incompatible(topic, publishers, subscribers))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args()

    import rclpy
    from rclpy.signals import SignalHandlerOptions

    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(NAME, enable_rosout=False, start_parameter_services=False)
    seen = {"nodes": set(), "topics": set(), "problems": set()}
    while not stop:
        look(node, **seen)
        time.sleep(0.5)
    a.out.write_text(json.dumps({key: sorted(value) for key, value in seen.items()}))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
