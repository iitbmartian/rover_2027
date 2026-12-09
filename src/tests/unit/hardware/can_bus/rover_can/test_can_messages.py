"""StatusArray and StatusRows: the rows of can/status survive the message."""

import pytest

pytest.importorskip("diagnostic_msgs")
from rover_can_supervisor.can_messages import StatusArray, StatusRows  # noqa: E402
from rover_can_supervisor.status.readings import Row  # noqa: E402

pytestmark = pytest.mark.unit


def test_rows_come_back_as_they_went():
    rows = [
        Row("can_supervisor: bus can0", "warn", "driver inactive", {"driver": "inactive"}, "can0"),
        Row("can_supervisor: overall", "error", "can0: bus off", {"buses": "1"}),
        Row("can_supervisor: system", "ok", "ok", {}),
    ]
    assert StatusRows.of(StatusArray.of(rows, stamp=None)) == [
        Row(r.name, r.level, r.message, dict(r.values), r.hardware_id) for r in rows
    ]
