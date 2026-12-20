"""Every joint with its value, age and reason, and one top row, as mobility/joint_health."""

import math
from dataclasses import dataclass

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rover_node_kit.node.topic_names import JOINT_HEALTH

from rover_drive_joints.health.joint_publication import JointPublication
from rover_drive_joints.health.joint_reasons import NOT_REPORTED, OK, WORDS

TOP_ROW = "joint_states"


@dataclass(frozen=True)
class JointRow:
    """One joint in the report: the verdict of the reasons and the latest values.

    Example:
        JointRow(level=0, reason="ok", board="fl", angle=0.1, speed=0.0, age=0.01)
    """

    level: int
    reason: str
    board: str
    angle: float = math.nan  # the steering angle or the accumulated wheel angle
    speed: float = math.nan
    age: float = math.nan  # s since its newest sample
    reasons: tuple = ()  # every reason that holds, the headline first; empty: only `reason`
    limit1: str = NOT_REPORTED  # pressed, released or not_reported
    limit2: str = NOT_REPORTED
    note: str = ""  # in words, what the node does about it: a duty it cuts


class JointHealthReport:
    """Publishes one DiagnosticArray each cycle. Nothing in mobility reads it.

    Example:
        report = JointHealthReport(node)
        report.publish(rows, verdict)  # rows: name -> JointRow; verdict: a Publication
    """

    def __init__(self, node):
        self._node = node
        self._publisher = node.create_publisher(DiagnosticArray, JOINT_HEALTH, 10)

    def publish(self, rows, verdict):
        """The top row first, then every row, with the latest values of each."""
        array = DiagnosticArray()
        array.header.stamp = self._node.get_clock().now().to_msg()
        reasons = {name: row.reason for name, row in rows.items()}
        level = DiagnosticStatus.OK if verdict.published else DiagnosticStatus.ERROR
        array.status.append(
            DiagnosticStatus(
                name=TOP_ROW,
                hardware_id="mobility",
                level=level,
                message=JointPublication.top_row_text(verdict, reasons),
            )
        )
        for name, row in rows.items():
            array.status.append(self._status(name, row))
        self._publisher.publish(array)

    @staticmethod
    def _status(name, row):
        values = [
            KeyValue(key="reason", value=row.reason),
            KeyValue(key="words", value=WORDS.get(row.reason, row.reason)),
            KeyValue(key="angle", value=f"{row.angle:.6f}"),
            KeyValue(key="speed", value=f"{row.speed:.6f}"),
            KeyValue(key="age", value=f"{row.age:.3f}"),
            KeyValue(key="reasons", value=",".join(row.reasons or (row.reason,))),
            KeyValue(key="limit1", value=row.limit1),
            KeyValue(key="limit2", value=row.limit2),
        ]
        message = row.reason if row.reason != OK else OK
        if row.note:
            values.append(KeyValue(key="note", value=row.note))
            message = f"{message}: {row.note}"
        return DiagnosticStatus(
            name=name, hardware_id=row.board, level=row.level, message=message, values=values
        )
