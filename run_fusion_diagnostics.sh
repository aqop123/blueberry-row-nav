#!/usr/bin/env bash
# Compare perception statistics with correct and deliberately biased lidar1 TF.
# Also records temporal jitter during a forward move (motion-distortion probe).
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
set -u

RESULTS="$ROOT/test_results"
mkdir -p "$RESULTS" "$ROOT/run_log"

cleanup() {
  pkill -f 'ign gazebo' >/dev/null 2>&1 || true
  pkill -f 'blueberry_sim_bringup/feedback_vel_bridge' >/dev/null 2>&1 || true
  pkill -f 'laser_bridge/dual_lidar_fusion_node' >/dev/null 2>&1 || true
  pkill -f 'blueberry_row_navigation/row_navigation' >/dev/null 2>&1 || true
  pkill -f 'blueberry_row_navigation/row_perception' >/dev/null 2>&1 || true
  pkill -f 'blueberry_row_navigation/row_navigation_viz' >/dev/null 2>&1 || true
  sleep 2
}
trap cleanup EXIT

wait_ready() {
  local deadline=$((SECONDS + 180))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if timeout 20 ros2 topic echo /row/observation --once >/dev/null 2>&1; then
      return 0
    fi
    sleep 2
  done
  return 1
}

run_probe() {
  local label="$1"
  local offsets="$2"
  echo "=== $label offsets=$offsets ==="
  cleanup
  ros2 launch blueberry_sim_bringup sim_row_nav.launch.py \
    headless:=true rviz:=false laser_alias_offsets:="$offsets" \
    >"$ROOT/run_log/fusion_${label}.log" 2>&1 &
  if ! wait_ready; then
    echo "$label: simulation not ready" >&2
    return 1
  fi
  timeout 120 ros2 run blueberry_sim_bringup fusion_diagnostics \
    --samples 60 --timeout 40 --goal-x 2.0 \
    --output "$RESULTS/$label.json"
}

run_probe fusion_baseline '[0.0, 0.0, 0.0, 0.0]'
run_probe fusion_extrinsic_offset '[0.0, 0.0, 0.1, 0.0]'

python3 - "$RESULTS" <<'PY'
import json
import sys
from pathlib import Path

results = Path(sys.argv[1])


def load(name):
    return json.loads((results / f'{name}.json').read_text(encoding='utf-8'))


base = load('fusion_baseline')['statistics']
biased = load('fusion_extrinsic_offset')['statistics']
fields = ('d_C', 'heading_error', 'corridor_width', 'confidence')
summary = {}
for field in fields:
    if field not in base or field not in biased:
        continue
    summary[field] = {
        'baseline_mean': base[field]['mean'],
        'offset_mean': biased[field]['mean'],
        'mean_shift': biased[field]['mean'] - base[field]['mean'],
        'baseline_std': base[field]['std'],
        'offset_std': biased[field]['std'],
    }
path = results / 'fusion_summary.json'
path.write_text(json.dumps(summary, indent=2), encoding='utf-8')
print(json.dumps(summary, indent=2))
PY
