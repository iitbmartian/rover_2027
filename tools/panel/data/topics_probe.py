"""Counts the messages of every topic, in a process of its own: hundreds of messages a second must
not slow the thread that sends the drive keys. Started by RosTopics, the Topics screen's side.

Each output line is JSON: {"topics": {name: [type, Hz or null]}} twice a second, and
{"echo": name, "text": message} for the topic asked for. [type] alone: counted, with no rate yet.
An input line is the name of the topic to echo, "" for none. The end of the input ends the
process, so it never outlives the panel.
"""

import json
import os
import sys
import threading
import time

from .topics_data import HEAVY, TopicRate, TopicWords

LOOK, ECHO = 0.5, 0.2  # s between two lists, and two texts of the echoed topic
DEPTH = 50
CUT = 64  # items of an array that are read for the echo: an image has a million


class TopicProbe:
    """Subscribes raw to every topic ever seen and counts, also while discovery misses it. Images
    and point clouds only while echoed: megabytes a second on the rover's Wi-Fi.

    Example:
        probe = TopicProbe(node, say=print)
        probe.look()   # subscribes to what is new and says every rate
    """

    def __init__(self, node, say, clock=time.monotonic):
        self._node, self._say, self._clock = node, say, clock
        self._known, self._subscriptions, self._counts, self._rates = {}, {}, {}, {}
        self._latest = None  # the newest bytes of the echoed topic
        self.wanted = ""

    def look(self):
        self._known.update({n: t[0] for n, t in self._node.get_topic_names_and_types() if t})
        types = self._known
        for name in set(self._subscriptions) - {n for n in types if self._counted(n, types[n])}:
            self._node.destroy_subscription(self._subscriptions.pop(name))
            self._counts.pop(name), self._rates.pop(name)
        for name, kind in types.items():
            if name not in self._subscriptions and self._counted(name, kind):
                self._subscribe(name, kind)
        self._say({"topics": {n: self._said(n, types[n]) for n in sorted(types)}})

    def _counted(self, name, kind) -> bool:
        return name == self.wanted or kind not in HEAVY

    def _subscribe(self, name, kind):
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message

        try:
            message = get_message(kind)
        except (ImportError, AttributeError, ValueError):
            return  # a type this build does not know stays in the list, with no rate
        self._counts[name] = 0
        self._rates[name] = TopicRate(self._clock())

        def heard(data):
            self._counts[name] += 1
            if name == self.wanted:
                self._latest = (name, message, data)

        qos = QoSProfile(depth=DEPTH, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self._subscriptions[name] = self._node.create_subscription(
            message, name, heard, qos, raw=True
        )

    def _said(self, name, kind) -> list:
        """[type, Hz]; [type, None] for a topic not counted; [type] while it has no reading yet."""
        if name not in self._counts:
            return [kind, None]
        hz = self._rates[name].read(self._clock(), self._counts[name])
        return [kind] if hz is None else [kind, hz]

    def echo(self):
        """Say the newest message of the topic asked for, once."""
        latest, self._latest = self._latest, None
        if latest is None or latest[0] != self.wanted:
            return
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.convert import message_to_ordereddict

        name, message, data = latest
        fields = message_to_ordereddict(
            deserialize_message(bytes(data), message), truncate_length=CUT
        )
        self._say({"echo": name, "text": TopicWords.yaml(fields)})


def main():
    import rclpy

    try:
        from rclpy.experimental import EventsExecutor as Executor  # many times faster
    except ImportError:
        from rclpy.executors import SingleThreadedExecutor as Executor
    os.nice(5)
    rclpy.init()
    node = rclpy.create_node("rover_panel_topics")
    probe = TopicProbe(node, lambda line: print(json.dumps(line), flush=True))

    def listen():
        for line in sys.stdin:
            probe.wanted = line.strip()
        os._exit(0)  # the panel closed the pipe, or is gone

    threading.Thread(target=listen, daemon=True).start()
    node.create_timer(LOOK, probe.look)
    node.create_timer(ECHO, probe.echo)
    executor = Executor()
    executor.add_node(node)
    executor.spin()


if __name__ == "__main__":
    main()
