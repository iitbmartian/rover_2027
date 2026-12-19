"""The forms of the Bench, and the raw readings of boards of any class. No ROS."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools" / "pi"))
from bench.bench_names import BenchNames  # noqa: E402
from bench.board_book import BoardBook  # noqa: E402
from bench.board_forms import BoardForms  # noqa: E402
from bench.pi_sensor_check import SensorCheck  # noqa: E402

pytestmark = pytest.mark.unit
READY = Msg(ready=True, reason="", heartbeat_delay=0.004)


@pytest.fixture
def book():
    return BoardBook(BoardForms.load(ROOT / "configs"))


def motor(angle=math.nan, current=math.nan, limit1=-1, limit2=-1):
    return Msg(angle=angle, current=current, limit1=limit1, limit2=limit2)


def stm32(magnet, encoder, limit1=0):
    one = Msg(magnet=magnet, encoder=-1, current=math.nan, limit1=limit1, limit2=0, rate=math.nan)
    two = Msg(magnet=-1, encoder=encoder, current=1.5, limit1=-1, limit2=-1, rate=2.0)
    return Msg(motor1=one, motor2=two)


def test_a_board_shows_the_fields_of_its_class_with_their_units(book):
    base = Msg(motor1=motor(1200.0, 512.0, limit1=1), motor2=motor(40.0, limit2=0))
    book.take_state("base", base, 10.0)
    book.take_health("base", READY, 10.0)
    text = "\n".join(book.lines("base", 10.1))
    for words in (
        "motor1.angle      1200 count",
        "motor1.current    512 adc",
        "LIMIT pressed",
        "free",
    ):
        assert words in text
    assert "motor2.current" not in text  # the base does not report it
    assert "ready, answers in 4 ms" in text
    assert book.plots("base", 10.1)[1] == ("motor2.angle", "count", 40.0)


def test_a_wheel_board_shows_raw_counts_and_no_angle_or_speed(book):
    book.take_state("br", stm32(magnet=2048, encoder=-310, limit1=1), 1.0)
    book.take_health("br", READY, 1.0)
    text = "\n".join(book.lines("br", 1.05))
    assert "motor1.magnet     2048 count" in text
    assert "motor2.encoder    -310 count" in text
    assert "motor1.limit1     LIMIT pressed" in text
    assert "deg" not in text and "steer" not in text and "drive" not in text
    assert book.plots("br", 1.05) == (
        ("motor1.magnet", "count", 2048),
        ("motor2.encoder", "count", -310),
    )


def test_a_sensor_check_is_shown_with_its_age(book):
    book.take_check("br", SensorCheck.from_bytes(bytes([0x20, 5, 1, 0])), 1.0)
    assert book.lines("br", 4.0)[-1] == "sensors   magnet ok, IMU ok, no I2C errors (3 s ago)"
    assert not any(line.startswith("sensors") for line in book.lines("wrist", 4.0))


def test_a_long_check_problem_is_cut_short(book):
    book.take_check("br", None, 1.0, "ssh to someone@somewhere failed: " + "x" * 100)
    line = book.lines("br", 1.0)[-1]
    assert len(line) < 70 and line.endswith("...")


def test_an_axis_says_its_state_in_words_and_an_error_blocks_it(book):
    book.take_health("elbow", READY, 0.0)
    book.take_state("elbow", Msg(axis_error=0, axis_state=8, procedure_result=-1), 0.0)
    text = "\n".join(book.lines("elbow", 0.1))
    assert "8 closed loop" in text and "n/a" in text and book.problem("elbow") == ""
    book.take_state("elbow", Msg(axis_error=0x20, axis_state=1, procedure_result=0), 0.2)
    assert book.problem("elbow") == "elbow reports error 0x20"


def test_a_silent_or_unready_board_takes_no_command(book):
    assert "not heard" in book.problem("wrist") and book.lines("wrist", 0.0)[0] == "no sensor data"
    book.take_health("wrist", Msg(ready=False, reason="no reply", heartbeat_delay=math.nan), 0.0)
    assert book.problem("wrist") == "wrist is not ready: no reply"


def test_an_old_reading_is_marked_and_not_drawn(book):
    book.take_state("wrist", Msg(motor1=motor(5.0), motor2=motor(6.0)), 0.0)
    assert "OLD" in "\n".join(book.lines("wrist", 2.0))
    assert [value for _, _, value in book.plots("wrist", 2.0)] == [None, None]


FORMS = BoardForms.load(ROOT / "configs")


def test_every_board_of_the_can_config_has_a_form():
    can = yaml.safe_load((ROOT / "configs/can/boards.yaml").read_text(encoding="utf-8"))
    assert set(FORMS) == set(can["boards"])
    assert all(box.default <= box.max for form in FORMS.values() for box in form.boxes)


def test_the_boxes_are_named_by_motor_or_message_field_never_by_wheel_part():
    names = {box.name for form in FORMS.values() for box in form.boxes}
    assert names == {"motor1", "motor2", "input_velocity"}
    assert [b.name for b in FORMS["fr"].boxes] == ["motor1", "motor2"]
    assert {b.max for b in FORMS["fr"].boxes} == {1.0}


def test_the_plots_name_raw_fields_of_the_state():
    assert FORMS["br"].plot == ("motor1.magnet", "motor2.encoder")
    fields = dict(FORMS["br"].fields)
    assert all(field in fields for field in FORMS["br"].plot)


def test_max_duty_of_the_command_line_caps_every_duty_box_and_no_other():
    forms = BoardForms.load(ROOT / "configs", max_duty=0.9)
    assert {b.max for b in forms["fl"].boxes} == {0.9}
    assert {b.max for b in forms["wrist"].boxes} == {0.2}
    assert forms["elbow"].box("input_velocity").max == 0.5


def test_a_wheel_board_answers_a_sensor_check_at_its_own_id():
    assert FORMS["br"].check_id == 0x063  # node 3 << 5 | type 3
    assert FORMS["wrist"].check_id is None and FORMS["elbow"].check_id is None


def test_the_clients_take_their_names_from_the_files(tmp_path):
    (tmp_path / "bench").mkdir()
    (tmp_path / "can").mkdir()
    node = {"run_action": "bench/go", "stop_all_service": "bench/halt"}
    (tmp_path / "bench" / "boards.yaml").write_text(yaml.safe_dump({"node": node}))
    topics = {"state": "raw/{board}/state", "health": "raw/{board}/health"}
    (tmp_path / "can" / "boards.yaml").write_text(yaml.safe_dump({"defaults": {"topics": topics}}))
    names = BenchNames.load(tmp_path)
    assert (names.run_action, names.stop_all_service) == ("bench/go", "bench/halt")
    assert (names.state_of("br"), names.health_of("br")) == ("raw/br/state", "raw/br/health")


def test_the_names_of_the_checkout_are_those_of_the_board_nodes():
    names = BenchNames.load(ROOT / "configs")
    assert (names.state_of("fr"), names.health_of("fr")) == ("hw/fr/state", "hw/fr/health")
