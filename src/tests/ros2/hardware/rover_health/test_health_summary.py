"""health_summary joins the verdicts into health/summary: required domains, optional ones, CAN."""

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rover_health.managers.health_summary_node import HealthSummaryNode
from rover_health.settings import PackageFiles
from rover_msgs.msg import BoardHealth, CanHealth
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for

pytestmark = pytest.mark.ros

FILES = PackageFiles()
TOPIC = "health/summary"


def node():
    args = FILES.arguments("health_summary")
    return HealthSummaryNode(cli_args=[*args, "-p", "rate:=20.0"])


def probe():
    p = Probe("summary_probe")
    p.listen(TOPIC, DiagnosticArray, 10)
    for name in ("power", "computers"):
        setattr(p, name, p.create_publisher(DiagnosticArray, f"health/{name}", 10))
    p.mobility = p.create_publisher(DiagnosticArray, "mobility/health", 10)
    p.can = p.create_publisher(CanHealth, "can/can0/health", LATCHED)
    return p


def verdict(level, state, message="x"):
    status = DiagnosticStatus(name="top", level=level, message=message)
    status.values = [KeyValue(key="state", value=state)]
    return DiagnosticArray(status=[status])


def top(p):
    status = p.messages(TOPIC)[-1].status[0]
    return status.level, {v.key: v.value for v in status.values}["state"]


def rows(p):
    return {s.name: s for s in p.messages(TOPIC)[-1].status}


def test_with_nothing_running_the_required_domains_are_silent(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        wait_for(lambda: p.count(TOPIC), 5, "a summary")
        assert top(p)[0] == DiagnosticStatus.ERROR
        assert rows(p)["health/summary/mobility"].level == DiagnosticStatus.STALE


def test_the_required_domains_ok_make_the_summary_ok_and_an_off_drive_does_not_matter(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        p.power.publish(verdict(DiagnosticStatus.OK, "ok"))
        p.computers.publish(verdict(DiagnosticStatus.OK, "ok"))
        wait_for(lambda: p.count(TOPIC) and top(p) == (DiagnosticStatus.OK, "ok"), 5, "ok")


def test_a_bad_domain_names_the_state_of_the_summary(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        p.power.publish(verdict(DiagnosticStatus.ERROR, "link_lost", "no packet"))
        p.computers.publish(verdict(DiagnosticStatus.OK, "ok"))
        wait_for(lambda: p.count(TOPIC) and top(p)[1] == "power:link_lost", 5, "power:link_lost")


def test_a_running_drive_that_is_bad_counts(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        p.power.publish(verdict(DiagnosticStatus.OK, "ok"))
        p.computers.publish(verdict(DiagnosticStatus.OK, "ok"))
        p.mobility.publish(verdict(DiagnosticStatus.ERROR, "no_feedback"))
        wait_for(lambda: p.count(TOPIC) and top(p)[1] == "mobility:no_feedback", 5, "mobility")


def test_a_can_bus_with_a_lost_board_is_an_error_that_names_it(ros):
    p, n = probe(), node()
    with ros.running(p, n):
        p.power.publish(verdict(DiagnosticStatus.OK, "ok"))
        p.computers.publish(verdict(DiagnosticStatus.OK, "ok"))
        board = BoardHealth(name="fl", state=BoardHealth.LOST, reason="no frames")
        p.can.publish(CanHealth(connected=True, bus_state="ok", driver_alive=True, boards=[board]))
        wait_for(lambda: p.count(TOPIC) and top(p)[1] == "can:board_unhealthy", 5, "can")
        assert "fl" in p.messages(TOPIC)[-1].status[0].message


def test_a_node_without_its_files_stops_and_names_the_missing_parameter(ros):
    with pytest.raises(ValueError, match="is not set"):
        HealthSummaryNode()
