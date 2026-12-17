#!/usr/bin/env bash
# 通过顶层 /greenhouse_navigate Action 执行一段垄内相对目标。
#
# 用法:
#   ./send_row_action.sh [x] [y] [yaw_deg]
#
# 示例:
#   ./send_row_action.sh 1.0 0 0       # 当前垄内前进 1 m
#   ./send_row_action.sh 0 0 90        # 原地左转 90°
#   ./send_row_action.sh 2.0 0.3 -45   # 前进 2m、左移 0.3m、右转 45°
#
# 与直接发布 /custom_goal 不同，本脚本无需手动切换 motion_arbiter 控制源。
set -eo pipefail

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
  exit 0
fi

if ! command -v ros2 >/dev/null 2>&1; then
  source /opt/ros/humble/setup.bash
fi
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "$ROOT/install/setup.bash" ]; then
  source "$ROOT/install/setup.bash"
fi

X="${1:-0.0}"
Y="${2:-0.0}"
YAW_DEG="${3:-0.0}"
YAW_RAD="$(python3 -c "import math; print(repr(math.radians(float('${YAW_DEG}'))))")"

echo "ROW_LOCAL goal: x=${X} y=${Y} yaw=${YAW_DEG}deg"
ros2 action send_goal /greenhouse_navigate \
  blueberry_navigation_interfaces/action/GreenhouseNavigate \
  "{task_mode: 2, row_local_goal: {x: ${X}, y: ${Y}, theta: ${YAW_RAD}}}"
