#!/usr/bin/env bash
# Quantify the TC-02 closed-loop position error of temp_odom.
#
# Runs the TC-02 acceptance case over several forward distances, then repeats
# the nominal 3.0 m goal a few times to expose run-to-run scatter.  Every run
# uses a fresh headless simulation, so no state leaks between samples.
#
# Usage:
#   ./run_tc02_precision.sh                 # default distances + repeats
#   ./run_tc02_precision.sh 1.0 2.0 3.0     # custom distances only
#   REPEATS=5 ./run_tc02_precision.sh       # override repeat count
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
set -u

RESULTS="$ROOT/test_results"
LOG="$ROOT/run_log/tc02_precision.log"
MANIFEST="$RESULTS/tc02_precision_manifest.txt"
mkdir -p "$RESULTS" "$ROOT/run_log"

DISTANCES=("$@")
if [ "${#DISTANCES[@]}" -eq 0 ]; then
  DISTANCES=(1.0 2.0 3.0 5.0)
fi
REPEATS="${REPEATS:-3}"
GOAL_Y="${GOAL_Y:-0.15}"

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

run_one() {
  local label="$1"
  local goal_x="$2"
  local output="$3"
  echo "=== $label (TC-02 goal_x=$goal_x goal_y=$GOAL_Y) ==="
  cleanup
  ros2 launch blueberry_sim_bringup sim_row_nav.launch.py \
    headless:=true rviz:=false \
    world_name:=blueberry_rows.world spawn_x:=0.0 spawn_y:=-7.0 \
    >"$LOG" 2>&1 &
  if ! wait_ready; then
    echo "$label: simulation not ready; see $LOG" >&2
    return 1
  fi
  timeout 180 ros2 run blueberry_sim_bringup sim_test_runner \
    --case TC-02 --goal-x "$goal_x" --goal-y "$GOAL_Y" --goal-yaw 0.0 \
    --timeout 90 --output "$RESULTS/$output.json"
  printf '%s|%s|%s\n' "$label" "$goal_x" "$output.json" >>"$MANIFEST"
}

: >"$MANIFEST"

for distance in "${DISTANCES[@]}"; do
  tag="d${distance//./p}"
  run_one "dist_${distance}m" "$distance" "tc02_prec_${tag}"
done

for ((i = 1; i <= REPEATS; i++)); do
  run_one "repeat_${i}" 3.0 "tc02_prec_rep${i}"
done

python3 - "$RESULTS" "$MANIFEST" <<'PY'
import json
import re
import statistics
import sys
from pathlib import Path

results = Path(sys.argv[1])
manifest = Path(sys.argv[2])

ERROR_RE = re.compile(r'error=([0-9.]+) m \(ex=([+-]?[0-9.]+), ey=([+-]?[0-9.]+)\)')
STOP_RE = re.compile(r'stop_travel=([0-9.]+) m \(telemetry=([0-9.]+) m\)')

runs = []
for line in manifest.read_text(encoding='utf-8').splitlines():
    label, goal_x, filename = line.split('|')
    payload = json.loads((results / filename).read_text(encoding='utf-8'))
    notes = ' '.join(str(note) for note in payload.get('notes', []))
    match = ERROR_RE.search(notes)
    if not match:
        continue
    stop_match = STOP_RE.search(notes)
    runs.append({
        'label': label,
        'goal_x': float(goal_x),
        'error_m': float(match.group(1)),
        'ex_m': float(match.group(2)),
        'ey_m': float(match.group(3)),
        'stop_truth_m': (float(stop_match.group(1))
                         if stop_match else None),
        'stop_telemetry_m': (float(stop_match.group(2))
                             if stop_match else None),
        'stop_verified': payload.get('stop_verified'),
        'elapsed_s': payload.get('elapsed_s'),
        'passed': payload.get('passed'),
    })

groups = {}
for run in runs:
    groups.setdefault(run['goal_x'], []).append(run)

stats = []
for goal_x in sorted(groups):
    errors = [run['error_m'] for run in groups[goal_x]]
    signed = [run['ex_m'] for run in groups[goal_x]]
    coast = [run['stop_truth_m'] for run in groups[goal_x]
             if run['stop_truth_m'] is not None]
    stats.append({
        'goal_x': goal_x,
        'runs': len(errors),
        'mean_error_m': statistics.mean(errors),
        'std_error_m': statistics.pstdev(errors) if len(errors) > 1 else 0.0,
        'min_error_m': min(errors),
        'max_error_m': max(errors),
        'mean_ex_m': statistics.mean(signed),
        'mean_stop_truth_m': statistics.mean(coast) if coast else None,
        'max_stop_truth_m': max(coast) if coast else None,
        'stop_verified': sum(
            bool(run['stop_verified']) for run in groups[goal_x]),
        'passed': sum(bool(run['passed']) for run in groups[goal_x]),
        'goal_x_margin_m': 0.05,
    })

summary = {'runs': runs, 'by_distance': stats}
path = results / 'tc02_precision_summary.json'
path.write_text(json.dumps(summary, indent=2), encoding='utf-8')
print(json.dumps(summary, indent=2))
PY
