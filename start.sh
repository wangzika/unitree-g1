#!/usr/bin/env bash
set -e
APP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
if [ -f "$APP_DIR/ros_ws/devel/setup.bash" ]; then
  source "$APP_DIR/ros_ws/devel/setup.bash"
elif [ -f "$HOME/HongTu/G1Nav2D/devel/setup.bash" ]; then
  source "$HOME/HongTu/G1Nav2D/devel/setup.bash"
fi
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
# Advertise the stable on-robot network; Wi-Fi DHCP addresses can change.
export ROS_IP="${ROS_IP:-192.168.123.164}"
exec /usr/bin/python3 "$APP_DIR/server.py" "$@"
