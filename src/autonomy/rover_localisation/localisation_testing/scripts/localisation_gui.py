#!/usr/bin/env python3
"""The window of the localisation tests, see localisation_testing.launch.py."""

import argparse
import sys

from localisation_testing.gui import main
from localisation_testing.session import DOMAIN
from localisation_testing.simulators import SIMULATORS

parser = argparse.ArgumentParser(description="the window of the localisation tests")
parser.add_argument("--out", default="", help="results folder, a new one per session when empty")
parser.add_argument("--domain", type=int, default=DOMAIN, help="ROS_DOMAIN_ID of the test runs")
parser.add_argument("--simulator", default="gazebo", choices=sorted(SIMULATORS))
args, _ = parser.parse_known_args()  # ros2 launch adds ROS arguments
sys.exit(main(args.out, args.domain, args.simulator))
