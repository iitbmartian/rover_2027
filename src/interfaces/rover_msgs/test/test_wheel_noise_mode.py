"""Tests for the WheelNoiseMode message. Expected values are literals, hand-checked."""

import math
import subprocess
import sys

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import WheelNoiseMode as Msg

pytestmark = pytest.mark.unit


def test_default_message_means_normal_operation():
    m = Msg()
    assert m.noisy_mode is False
    assert m.mean == 0.0
    assert m.stddev == 0.0


def test_round_trip_keeps_values():
    m = Msg(noisy_mode=True, mean=0.25, stddev=0.5)
    r = deserialize_message(serialize_message(m), Msg)
    assert (r.noisy_mode, r.mean, r.stddev) == (True, 0.25, 0.5)


def test_field_names_and_types_are_stable():
    assert Msg.get_fields_and_field_types() == {
        "noisy_mode": "boolean",
        "mean": "double",
        "stddev": "double",
    }


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_values_cross_the_wire_unchanged(bad):
    # The message cannot reject these, so every consumer has to validate them.
    r = deserialize_message(serialize_message(Msg(noisy_mode=True, mean=bad, stddev=bad)), Msg)
    assert math.isnan(r.mean) if math.isnan(bad) else r.mean == bad


SERIALIZE = (
    "from rclpy.serialization import deserialize_message, serialize_message\n"
    "from rover_msgs.msg import WheelNoiseMode as M\n"
    "m = M(noisy_mode=True, mean={mean}, stddev={stddev})\n"
    "r = deserialize_message(serialize_message(m), M)\n"
    "print(r.mean, r.stddev)\n"
)


def run_snippet(mean, stddev):
    # A subprocess, because the failure below can abort the whole interpreter.
    return subprocess.run(
        [sys.executable, "-c", SERIALIZE.format(mean=mean, stddev=stddev)],
        capture_output=True,
        text=True,
        timeout=30,
    )


def test_float_values_serialize():
    r = run_snippet("0.0", "1.0")
    assert r.returncode == 0
    assert r.stdout.split() == ["0.0", "1.0"]


@pytest.mark.xfail(
    strict=True,
    reason="generated Python types accept an int for a float field. A debug build then aborts "
    "in the C serializer, a release build sends wrong values. Producers must pass floats.",
)
def test_integer_values_arrive_unchanged_without_aborting():
    r = run_snippet("0", "1")
    assert r.returncode == 0
    assert r.stdout.split() == ["0.0", "1.0"]
