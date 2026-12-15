#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_ARGS=("$@")
set --

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  source /opt/ros/noetic/setup.bash
else
  echo "未找到 /opt/ros/noetic/setup.bash；模拟工具需要 ROS1 Noetic。" >&2
  exit 1
fi

if [[ -n "${ROS1_SETUP:-}" ]]; then
  source "$ROS1_SETUP"
elif [[ -f /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash ]]; then
  source /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash
fi

python3 -c 'import rospy, rosbag, tkinter' || {
  echo "ROS Python 或 tkinter 不可用，请检查容器环境。" >&2
  exit 1
}

exec python3 "$SCRIPT_DIR/simulated_topics.py" --launch-ui "${APP_ARGS[@]}"
