"""The F310 file as it is: the left stick drives as W A S D, the rest moves the arm at the same
time, Back steps the mode once per press and Start is the e-stop."""

import pytest
from nodes import joystick
from rover_msgs.msg import ArmModes
from rover_msgs.srv import SetArmMode
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import Probe, wait_for
from rover_test_utils.steer_mode import OfferedModes
from sensor_msgs.msg import Joy
from std_msgs.msg import String

pytestmark = pytest.mark.ros

LX, LY, LT, RX, RY, RT, DX, DY = range(8)
A, B, X, Y, LB, RB, BACK, START = range(8)


def pad(axes=None, pressed=()):
    """A Joy of the F310 at rest, with the given axes moved and buttons down."""
    values = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    for i, v in (axes or {}).items():
        values[i] = v
    return Joy(axes=values, buttons=[1 if i in pressed else 0 for i in range(11)])


@pytest.fixture
def node(ros):
    made = joystick(f310=True)
    made.sent, made.arm_sent = [], []
    made.send = lambda twist, engaged=True: made.sent.append(twist)
    made.send_arm = lambda d, engaged=True, braking=False: made.arm_sent.append(dict(d))
    yield made
    made.destroy_node()


def drive(node, mode, msg, seconds=3.0):
    OfferedModes.teach(node, mode)
    for _ in range(round(seconds / node.dt)):
        node.on_joy(msg)
        node.tick()
    return node.sent[-1]


def test_the_left_stick_drives_without_a_dead_man(node):
    assert drive(node, "ackermann", pad({LY: 1.0})).linear.x > 0.0
    assert drive(node, "ackermann", pad({LY: -1.0})).linear.x < 0.0


def test_left_and_right_turn_or_crab_as_a_and_d_do(node):
    assert drive(node, "ackermann", pad({LX: 1.0, LY: 1.0})).angular.z > 0.0
    crab = drive(node, "crab", pad({LX: 1.0, LY: 1.0}))
    assert crab.linear.y > 0.0 and crab.angular.z == 0.0
    assert drive(node, "spot", pad({LX: -1.0})).angular.z < 0.0


def test_the_right_stick_does_not_drive(node):
    still = drive(node, "ackermann", pad({RX: 1.0, RY: 1.0}))
    assert (still.linear.x, still.linear.y, still.angular.z) == (0.0, 0.0, 0.0)


def test_back_asks_for_the_next_mode_once_per_press(node):
    asked = []
    node.request_next_mode = lambda: asked.append(1)
    node.on_joy(pad())
    for _ in range(20):  # held, and the driver repeats it
        node.on_joy(pad(pressed=(BACK,)))
    assert len(asked) == 1
    node.on_joy(pad())
    node.on_joy(pad(pressed=(BACK,)))
    assert len(asked) == 2


def test_start_is_the_estop_and_b_no_longer_is(node):
    toggled = []
    node.toggle_estop = lambda: toggled.append(1)
    node.on_joy(pad())
    node.on_joy(pad(pressed=(B,)))
    node.on_joy(pad(pressed=(A,)))
    assert toggled == []
    node.on_joy(pad(pressed=(START,)))
    node.on_joy(pad(pressed=(START,)))
    assert toggled == [1]


@pytest.mark.parametrize(
    ("msg", "moved"),
    [
        (pad({RY: 1.0}), {"shoulder": 1.0}),
        (pad({RX: 1.0}), {"base": 1.0}),
        (pad({RT: -1.0}), {"elbow": 1.0}),
        (pad({LT: -1.0}), {"elbow": -1.0}),
        (pad({DX: 1.0}), {"gripper": 1.0}),
        (pad({DY: -1.0}), {"gripper_servo": -1.0}),
        (pad(pressed=(X,)), {"wrist_roll": 1.0}),
        (pad(pressed=(B,)), {"wrist_roll": -1.0}),
        (pad(pressed=(Y,)), {"wrist_pitch": 1.0}),
        (pad(pressed=(A,)), {"wrist_pitch": -1.0}),
    ],
)
def test_each_arm_control(node, msg, moved):
    node.on_joy(msg)
    assert {k: v for k, v in node.arm_targets.items() if v} == pytest.approx(moved)


def test_the_arm_does_not_move_at_rest(node):
    node.on_joy(pad())
    assert not any(node.arm_targets.values())


def test_the_drive_and_the_arm_move_at_once(node):
    drive(node, "ackermann", pad({LY: 1.0}, pressed=(X,)), seconds=0.5)
    assert node.sent[-1].linear.x > 0.0
    assert node.arm_sent[-1]["wrist_roll"] == 1.0
    assert node.active_context == "drive"


DIAGONAL = 0.7071  # a round stick pushed fully to a diagonal


def test_a_full_diagonal_drives_as_fast_as_straight_ahead(node):
    straight = drive(node, "ackermann", pad({LY: 1.0})).linear.x
    diagonal = drive(node, "ackermann", pad({LY: DIAGONAL, LX: DIAGONAL}))
    assert diagonal.linear.x == pytest.approx(straight, abs=1e-3)
    assert diagonal.angular.z > 0.0


def test_in_ackermann_back_and_left_turns_as_a_car_reversing_left(node):
    forward_left = drive(node, "ackermann", pad({LY: 1.0, LX: 1.0}))
    back_left = drive(node, "ackermann", pad({LY: -1.0, LX: 1.0}))
    assert forward_left.angular.z > 0.0
    assert back_left.linear.x < 0.0 and back_left.angular.z == pytest.approx(
        -forward_left.angular.z, abs=1e-3
    )


@pytest.mark.parametrize("mode", ["crab", "spot"])
def test_other_modes_do_not_flip_in_reverse(node, mode):
    forward = drive(node, mode, pad({LY: 1.0, LX: 1.0}))
    back = drive(node, mode, pad({LY: -1.0, LX: 1.0}))
    assert (back.linear.y, back.angular.z) == pytest.approx(
        (forward.linear.y, forward.angular.z), abs=1e-3
    )


LOGO = 8
OLD_ARM_TOPICS = {
    "/wrist_commands",
    "/base_commands",
    "/gripper_commands",
    "/arm_position_commands",
    "/teleop/arm_mode",
}


class FakeArmMode(Probe):
    """Stands in for arm_mode of rover_arm_control: the modes and the mode in use, latched, and
    arm/set_mode, which takes every mode it is asked for and reports it."""

    def __init__(self):
        super().__init__("fake_arm_mode")
        self.asked = []
        self.create_publisher(ArmModes, "arm/modes", LATCHED).publish(
            ArmModes(modes=["joint", "ik"])
        )
        self.state = self.create_publisher(String, "arm/mode", LATCHED)
        self.state.publish(String(data="joint"))
        self.create_service(SetArmMode, "arm/set_mode", self._serve)

    def _serve(self, request, response):
        self.asked.append(request.mode)
        self.state.publish(String(data=request.mode))
        response.success, response.message = True, "ok"
        return response


def press_logo(node):
    node.on_joy(pad())
    node.on_joy(pad(pressed=(LOGO,)))


def test_the_logo_button_asks_for_the_next_arm_mode_and_wraps(ros):
    arm, made = FakeArmMode(), joystick(f310=True)
    with ros.running(arm, made):
        wait_for(lambda: made.arm_mode == "joint", 10, "the arm mode")

        def asked_once():  # a press before the service is up is logged and sent nowhere
            if not arm.asked:
                press_logo(made)
            return bool(arm.asked)

        wait_for(asked_once, 10, "the call")
        wait_for(lambda: made.arm_mode == "ik", 10, "the switch to ik")
        assert arm.asked == ["ik"]
        press_logo(made)
        wait_for(lambda: made.arm_mode == "joint", 10, "the switch back to joint")
        assert arm.asked == ["ik", "joint"]


def test_the_logo_button_asks_nothing_before_the_arm_modes_are_known(node):
    asked = []
    node.arm_mode_channel.choose = asked.append
    press_logo(node)
    node.on_arm_mode(String(data="joint"))
    press_logo(node)
    assert asked == []
    node.on_arm_modes(ArmModes(modes=["joint", "ik"]))
    press_logo(node)
    assert asked == ["ik"]


def test_the_arm_mode_alone_is_not_enough_either(node):
    asked = []
    node.arm_mode_channel.choose = asked.append
    node.on_arm_modes(ArmModes(modes=["joint", "ik"]))
    press_logo(node)
    assert asked == []


def test_no_arm_motor_topic_and_no_arm_mode_topic_is_published(node):
    published = {
        name
        for name, _ in node.get_publisher_names_and_types_by_node(
            node.get_name(), node.get_namespace()
        )
    }
    assert "/arm/jog" in published
    assert not published & OLD_ARM_TOPICS
