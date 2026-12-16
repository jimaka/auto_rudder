#!/usr/bin/env bash
# Start the bridge in the ROS1 environment. Keep ROS launch arguments away from setup.bash.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == "--docker" ]]; then
  shift
  exec python3 "$HERE/bridge_docker.py" "$@"
fi
ARGS=("$@")
set --
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "未找到 ROS1 Noetic。宿主机上可使用 bridge.sh --docker 启动容器内的仿真。" >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
if [[ -n "${ROS1_SETUP:-}" ]]; then
  source "$ROS1_SETUP"
elif [[ -f /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash ]]; then
  source /home/elane/intelligent_shipping_ws/ship_control/devel/setup.bash
fi
exec python3 "$HERE/ros1_bridge.py" "${ARGS[@]}"
