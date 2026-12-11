"""Record every topic into a rosbag (sqlite3), for a Pi without `ros2 bag`. Stop with Ctrl+C.

python3 record_bag.py <folder>
"""

import sys

import rosbag2_py

storage = rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="sqlite3")
options = rosbag2_py.RecordOptions()
options.all_topics = True
options.rmw_serialization_format = "cdr"
rosbag2_py.Recorder().record(storage, options)
