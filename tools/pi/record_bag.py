"""Record a rosbag (sqlite3), for a Pi without `ros2 bag`. Stop with Ctrl+C.

python3 record_bag.py <folder>

Every topic but the raw CAN frames (can/<board>/rx and tx): candump logs those far more cheaply,
and recording them here took most of a CPU core of the Pi, enough to delay the wheel feedback.
"""

import sys

import rosbag2_py

RAW_CAN = r"^/can/[^/]+/(rx|tx)$"

storage = rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="sqlite3")
options = rosbag2_py.RecordOptions()
options.all_topics = True
options.exclude_regex = RAW_CAN
options.rmw_serialization_format = "cdr"
rosbag2_py.Recorder().record(storage, options)
