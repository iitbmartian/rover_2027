#!/bin/sh
# Run before the bridge starts (ExecStartPre of rover-bridge, with /etc/rover/ros.env sourced).
# Refuses when a bridge already runs on this site's DDS domain: two gateways would forward everything twice.
# A bridge that crashed hard is still listed until its DDS lease runs out, so the restart then waits for that.
if ros2 node list --no-daemon --spin-time 2 2>/dev/null | grep -qx '/zenoh_bridge_ros2dds'; then
  echo "bridge_guard: a zenoh bridge already runs on ROS_DOMAIN_ID=$ROS_DOMAIN_ID, not starting a second" >&2
  exit 1
fi
