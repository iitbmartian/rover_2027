"""The parameter file of each board node, <board>_board, from boards.yaml."""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.board_node_parameters import BoardNodeParameters, program  # noqa: E402
from rover_configs.config_error import ConfigError  # noqa: E402
from rover_configs.loader import ConfigLoader  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
ARM = ("wrist", "base", "shoulder", "elbow", "gripper")


@pytest.fixture(scope="module")
def config():
    return ConfigLoader(REPO / "configs").load()


@pytest.fixture(scope="module")
def nodes(config):
    return BoardNodeParameters(config).nodes()


def test_every_board_has_a_node(nodes):
    assert sorted(nodes) == sorted(f"{b}_board" for b in (*WHEELS, *ARM))


@pytest.mark.parametrize("board", (*WHEELS, *ARM))
def test_a_node_names_its_board_topics_and_depths(nodes, board):
    found = nodes[f"{board}_board"]
    assert found["board"] == board
    assert found["rx_topic"] == f"can/{board}/rx"
    assert found["tx_topic"] == f"can/{board}/tx"
    assert found["health_topic"] == f"hw/{board}/health"
    assert found["diagnostics_topic"] == "diagnostics"
    assert found["rx_depth"] == 1000
    assert (found["diagnostics_rate"], found["health_period"]) == (2.0, 0.5)
    assert found["restart_delay"] == 0.5


@pytest.mark.parametrize("board", (*WHEELS, *ARM))
def test_a_node_gets_its_dump_service_and_the_trace_defaults(nodes, board):
    found = nodes[f"{board}_board"]
    assert found["dump_service"] == f"{board}_board/dump"
    assert (found["trace.direction"], found["trace.throttle"]) == ("none", 0.5)
    assert found["event_log_size"] == 50


def test_an_stm32_board_is_asked_and_judged_by_its_reply_status_and_ready_rules(nodes, config):
    found = nodes["fr_board"]
    assert found["node_id"] == config.node("fr").node_id == 1
    assert found["heartbeat.request"] == "heartbeat"
    assert (found["heartbeat.period"], found["heartbeat.timeout"]) == (0.1, 0.2)
    assert found["heartbeat.value_max"] == 255
    assert found["rx.heartbeat_reply.type"] == 6
    assert found["rx.heartbeat_reply.length"] == 8
    assert found["rx.heartbeat_reply.field.config_hash.offset"] == 4
    assert found["rx.heartbeat_reply.field.sum.type"] == "uint16"
    assert found["tx.heartbeat.type"] == 2 and found["tx.heartbeat.length"] == 2
    assert found["tx.heartbeat.field.second.offset"] == 1
    assert found["status.field"] == "heartbeat_reply.state"
    assert found["status.names"][0] == "restarted" and len(found["status.names"]) == 6
    assert found["ready.conditions"] == ["protocol", "configuration", "fresh_start"]
    assert found["ready.protocol.equals"] == 3
    assert found["ready.fresh_start.status"] == "restarted"
    assert found["ready.fresh_start.clear"] is True


def test_the_config_hash_is_left_to_the_launch(nodes, config):
    assert "ready.configuration.equals" not in nodes["fr_board"]
    parameters = BoardNodeParameters(config)
    assert parameters.hashed("fr") == ["ready.configuration.equals"]
    assert parameters.hashed("wrist") == ["ready.configuration.equals"]
    assert parameters.hashed("shoulder") == []


def test_an_odrive_sends_its_heartbeat_unasked(nodes):
    found = nodes["shoulder_board"]
    assert found["heartbeat.reply"] == "heartbeat" and found["heartbeat.timeout"] == 0.5
    assert [k for k in found if k.startswith("heartbeat.request")] == []
    assert found["tx_depth"] == 4
    assert found["rx.heartbeat.fields"] == ["axis_error", "axis_state", "procedure_result"]


def test_a_node_names_its_state_and_command_topics_and_takes_commands(nodes):
    for board in (*WHEELS, *ARM):
        found = nodes[f"{board}_board"]
        assert found["state_topic"] == f"hw/{board}/state"
        assert found["command_topic"] == f"hw/{board}/command"
        assert "brake_topic" not in found  # the command mux knows the brake, not the board node
        assert (found["state_depth"], found["command_depth"]) == (10, 1)
        assert found["accept_commands"] is True


def test_an_stm32_board_decodes_the_raw_values_of_its_sensor_frames(nodes):
    found = nodes["fr_board"]
    assert found["rx_frames"] == ["motor1_sensors", "motor2_sensors"]
    assert found["rx.motor1_sensors.fields"][:3] == [
        "motor1.board_time",
        "motor1.limit1",
        "motor1.limit2",
    ]
    assert found["rx.motor1_sensors.field.motor1.encoder.range"] == 65536
    assert found["rx.motor1_sensors.field.motor1.magnetic_encoder.invalid"] == 65535
    assert found["rx.motor1_sensors.field.motor1.imu.gyro_rate.invalid"] == -32768
    assert found["rx.motor2_sensors.field.motor2.current.unit"] == "A"
    assert found["rx.motor1_sensors.field.motor1.limit2.mask"] == 0x80


def test_an_stm32_board_encodes_its_motors_frame_with_full_and_a_counter(nodes):
    found = nodes["fr_board"]
    assert found["tx_frames"] == ["motors"]
    assert found["tx.motors.fields"] == ["motor2.duty", "motor1.duty", "sequence"]
    assert found["tx.motors.safe"] == [0, 0, 0, 0, 0]
    assert found["tx.motors.field.motor2.duty.full"] == 1000.0
    assert found["tx.motors.field.sequence.counter"] == [1, 255]
    assert "tx.motors.field.sequence.full" not in found


def test_the_gripper_has_one_motor_and_a_servo_byte_and_no_second_sensor_frame(nodes):
    found = nodes["gripper_board"]
    assert found["rx_frames"] == ["motor1_sensors"]
    assert found["tx.motors.length"] == 6
    assert found["tx.motors.fields"] == ["motor1.duty", "sequence", "servo"]
    assert found["tx.motors.field.servo.offset"] == 5
    assert found["tx.motors.field.servo.full"] == 255.0
    assert "tx.motors.field.motor2.duty.offset" not in found


def test_an_odrive_decodes_its_heartbeat_and_encodes_its_command_frames(nodes):
    found = nodes["shoulder_board"]
    assert found["rx_frames"] == ["heartbeat", "encoder_estimates"]
    assert found["tx_frames"] == [
        "clear_errors",
        "pos_gain",
        "vel_gains",
        "limits",
        "axis_state",
        "controller_mode",
        "input_pos",
        "input_vel",
    ]
    assert found["tx.clear_errors.send_when"] == "clear_errors"
    assert found["tx.input_pos.field.velocity_feedforward.scale"] == 0.001
    assert "tx.input_pos.safe" not in found  # a position is no stop
    assert found["tx.controller_mode.cancels"] == ["input_vel"]
    assert found["tx.input_vel.at_start"] is False
    assert found["tx.input_vel.field.input_velocity.type"] == "float32"
    assert not [k for k in found if k.startswith("tx.estop")]


def test_the_message_pair_picks_the_program(config):
    parameters = BoardNodeParameters(config)
    assert {parameters.program_of(b) for b in (*WHEELS, "wrist", "base")} == {"stm32_board_node"}
    assert parameters.program_of("gripper") == "stm32_servo_board_node"
    assert parameters.program_of("elbow") == "odrive_axis_node"


def test_a_message_pair_without_a_program_is_refused():
    with pytest.raises(ConfigError, match="has no board node"):
        program("servo", "drill")
