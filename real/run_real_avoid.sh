#!/usr/bin/env bash
set -e
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
GO2_IFACE="${GO2_IFACE:-eth0}"
source /opt/ros/humble/setup.bash
if [ -n "${UNITREE_ROS2_SETUP:-}" ] && [ -f "$UNITREE_ROS2_SETUP" ]; then
  source "$UNITREE_ROS2_SETUP"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${GO2_IFACE}\" priority=\"default\" multicast=\"default\" /></Interfaces></General></Domain></CycloneDDS>"
exec /usr/bin/python3 "$REPO_DIR/real/real_avoid_test.py" --repo-dir "$REPO_DIR" "$@"
