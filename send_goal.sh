#!/usr/bin/env bash
# 向 /custom_goal 发布一个以“度”为单位的偏航角目标。
#
# 用法:
#   ./send_goal.sh [x] [y] [yaw_deg] [frame_id]
#
# 示例:
#   ./send_goal.sh 0 0 90          # 原地左转 90°
#   ./send_goal.sh 2.0 0.3 -45     # 前进 2m、左移 0.3m，同时右转 45°
#   ./send_goal.sh 1.0 0 0         # 纯平移 1m
#
# 说明:
#   - yaw_deg 为相对接收瞬间 base_link 的增量角度，逆时针为正（REP-103）。
#   - 平面运动只需四元数的 z / w 分量，本脚本自动把角度转成四元数。
set -euo pipefail

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
  exit 0
fi

# 没 source 环境时自动尝试 Humble，避免每次新开终端都要手动 source。
if ! command -v ros2 >/dev/null 2>&1; then
  if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  else
    echo "错误: 找不到 ros2，请先 source /opt/ros/<distro>/setup.bash" >&2
    exit 1
  fi
fi

X="${1:-0.0}"
Y="${2:-0.0}"
YAW_DEG="${3:-0.0}"
FRAME="${4:-base_link}"

# 度 -> 弧度 -> 四元数 (z, w)
read -r QZ QW < <(python3 - "$YAW_DEG" <<'PY'
import math
import sys

yaw = math.radians(float(sys.argv[1]))
print(f"{math.sin(yaw / 2.0):.17g} {math.cos(yaw / 2.0):.17g}")
PY
)

echo "发布目标: frame_id=${FRAME} x=${X} y=${Y} yaw=${YAW_DEG}deg (q.z=${QZ}, q.w=${QW})"

ros2 topic pub --once --keep-alive 0.5 /custom_goal \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: ${FRAME}},
    pose: {position: {x: ${X}, y: ${Y}, z: 0.0},
           orientation: {x: 0.0, y: 0.0, z: ${QZ}, w: ${QW}}}}"
