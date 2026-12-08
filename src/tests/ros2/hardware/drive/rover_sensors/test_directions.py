"""Every setting of rover_sensors config/directions.yaml is flipped here and the readings have to
turn with it. The file as it is changes nothing."""

from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rclpy.parameter import Parameter
from rclpy.time import Time
from rover_msgs.msg import CanFrame, WheelEncoders
from rover_node_kit.values.wheels import WHEELS
from rover_sensors.drive_sensor_node import READINGS, DriveSensorNode
from rover_test_utils import NodeProcess, Probe, settle, wait_for, yaml_parameters
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_sensors"))
DIRECTIONS = SHARE / "config" / "directions.yaml"
LIMIT = 10
SWAP, ONE = "swap_limit_switches", "limit_pressed_is_one"


def leaves(node):
    return yaml_parameters(DIRECTIONS, node)


def switches(ros, node, files, boards, params):
    """ls_<board> for a limit frame [200, 0] (left reads set) of each board."""
    program = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    argv = [str(program / f"{node}_node"), "--ros-args"]
    for path in files:
        argv += ["--params-file", str(path)]
    for name, value in params.items():
        argv += ["-p", f"{name}:={str(value).lower()}"]
    probe = Probe(f"{node}_directions")
    rx = {b: probe.create_publisher(CanFrame, f"can/{b}/rx", 100) for b in boards}
    for board in boards:
        probe.listen(f"ls_{board}", Int8MultiArray, 100)
    with ros.running(probe), NodeProcess(argv):
        for board in boards:
            wait_for(rx[board].get_subscription_count, 10.0, "the sensor node")
            wait_for(lambda b=board: probe.count_publishers(f"ls_{b}"), 10.0, "ls")
        settle(0.3)
        for board in boards:
            rx[board].publish(CanFrame(type=LIMIT, length=2, data=[200, 0, 0, 0, 0, 0, 0, 0]))
        for board in boards:
            probe.wait_for_messages(f"ls_{board}")
        return {board: probe.data(f"ls_{board}")[0] for board in boards}


# what [left set, right clear] reads as with the two settings
READ = {(False, True): [1, 0], (True, True): [0, 1], (False, False): [0, 1], (True, False): [1, 0]}


def wheels(ros, file, params):
    files = [full(SHARE / "config" / "wheels.yaml"), *([DIRECTIONS] if file else [])]
    return switches(ros, "wheel_sensor", files, WHEELS, params)


@pytest.mark.limit(40)
@pytest.mark.parametrize("file", [True, False], ids=["with the file", "code defaults"])
def test_the_file_as_it_is_changes_no_switch(ros, file):
    assert wheels(ros, file, {}) == dict.fromkeys(WHEELS, [1, 0])


@pytest.mark.limit(40)
@pytest.mark.parametrize("wheel", WHEELS)
@pytest.mark.parametrize("swap,one", [(True, True), (False, False), (True, False)])
def test_the_limit_switches_of_one_wheel_alone(ros, wheel, swap, one):
    got = wheels(ros, True, {f"{wheel}.{SWAP}": swap, f"{wheel}.{ONE}": one})
    assert got == {w: READ[swap, one] if w == wheel else [1, 0] for w in WHEELS}


@pytest.mark.limit(40)
@pytest.mark.parametrize("swap,one", READ)
def test_the_limit_switches_of_the_link_base(ros, swap, one):
    files = [full(SHARE / "config" / "arm.yaml"), DIRECTIONS]
    got = switches(ros, "base_sensor", files, ("base",), {SWAP: swap, ONE: one})
    assert got == {"base": READ[swap, one]}


def measured(**changed):
    """wheel -> reading -> what two samples give: the value each steering sensor hands to the
    filter, the wheel speed and angle of the drive counter, and the filtered steering angle."""
    values = {**leaves("drive_sensor"), **changed, "backend": "dryrun", "startup_guard": False}
    node = DriveSensorNode(parameter_overrides=[Parameter(n, value=v) for n, v in values.items()])
    try:
        taken = {w: [] for w in WHEELS}
        for wheel in WHEELS:
            update = node.est[wheel].update

            def record(z, trust, w=wheel, update=update):
                taken[w].append(z)
                update(z, trust)

            node.est[wheel].update = record
        now = node.get_clock().now().nanoseconds
        for age, count in ((0.05, 1000), (0.0, 1100)):
            for wheel in WHEELS:
                msg = WheelEncoders(has_motor=True, has_sensor=True)
                msg.steer_mag, msg.steer_quad, msg.steer_rate = 500, 30, 400
                msg.drive_quad = count
                msg.header.stamp = Time(nanoseconds=now - int(age * 1e9)).to_msg()
                node.on_encoder(wheel, msg)
        node._publish_state(now * 1e-9)
        out = {}
        for w in WHEELS:
            magnet, counter, gyro = taken[w][-1]
            out[w] = {
                "steer_magnet": (magnet,),
                "steer_counter": (counter,),
                "steer_gyro": (gyro,),
                "drive_counter": (node.vel[f"{w}_drive"], node.drive_pos[f"{w}_drive"]),
                "angle": (node.pos[f"{w}_steer"],),
            }
        return out
    finally:
        node.destroy_node()


# the two runs differ in the rounding of their stamps, about 1e-5 of a time step
def same(sign, values):
    return pytest.approx([sign * v for v in values], rel=1e-4, abs=1e-9)


@pytest.mark.parametrize("wheel", WHEELS)
@pytest.mark.parametrize("reading", READINGS)
def test_one_invert_turns_one_reading_of_one_wheel(ros, wheel, reading):
    before = measured()
    after = measured(**{f"wheels.{wheel}.{reading}.invert": True})
    assert all(abs(value) > 1e-3 for value in before[wheel][reading])
    for w in WHEELS:
        for other in READINGS:
            sign = -1.0 if (w, other) == (wheel, reading) else 1.0
            assert after[w][other] == same(sign, before[w][other]), (w, other)


def test_all_three_steering_inverts_turn_the_angle_as_the_old_sign_did(ros):
    before = measured()
    after = measured(**{f"wheels.fl.{r}.invert": True for r in READINGS[:3]})
    assert abs(before["fl"]["angle"][0]) > 1e-3
    assert after["fl"]["angle"] == same(-1.0, before["fl"]["angle"])
    assert after["fr"]["angle"] == same(1.0, before["fr"]["angle"])


def test_every_setting_of_the_file_is_flipped_here():
    blocks = yaml.safe_load(DIRECTIONS.read_text())
    found = {(block, name) for block in blocks for name in leaves(block)}
    tested = {("drive_sensor", f"wheels.{w}.{r}.invert") for w in WHEELS for r in READINGS}
    tested |= {("wheel_sensor", f"{w}.{key}") for w in WHEELS for key in (SWAP, ONE)}
    tested |= {("base_sensor", key) for key in (SWAP, ONE)}
    assert found == tested


def test_the_old_sign_of_a_reading_is_refused(ros):
    overrides = [
        Parameter("backend", value="dryrun"),
        Parameter("joints.fl_drive.sign", value=-1.0),
    ]
    with pytest.raises(ValueError, match="invert"):
        DriveSensorNode(parameter_overrides=overrides)
