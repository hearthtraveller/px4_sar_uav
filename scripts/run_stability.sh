#!/usr/bin/env bash
# Repeat a fresh-acquire flight N times with a full clean sim reset between runs.
# Usage: run_stability.sh <cone|orange> <N>
set -uo pipefail

_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${_dir}/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source "${_dir}/env.sh" >/dev/null 2>&1

TARGET="${1:-cone}"
N="${2:-3}"
case "$TARGET" in
  cone)
    TASK="examples/tasks/fresh_acquire_cone.json"
    PROMPT="cone"
    ;;
  orange)
    TASK="examples/tasks/fresh_acquire_orange.json"
    PROMPT="orange ball"
    ;;
  *)
    echo "usage: $0 <cone|orange> <N>" >&2
    exit 2
    ;;
esac

STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="${ROOT}/logs/stability/${TARGET}_${STAMP}"
mkdir -p "$OUT"
SUMMARY="$OUT/summary.txt"
echo "target=$TARGET n=$N task=$TASK out=$OUT" | tee "$SUMMARY"

kill_stack () {
  bash scripts/stop_stack.sh >/dev/null 2>&1 || true
  pkill -f 'install/perception/lib/perception/victim_detecto[r]' 2>/dev/null || true
  pkill -f 'ros2 run perception victim_detecto[r]' 2>/dev/null || true
  pkill -f 'flight_superviso[r]' 2>/dev/null || true
  pkill -f 'px4_sitl_default/bin/p[x]4' 2>/dev/null || true
  sleep 3
}

reset_airsim () {
  python3 - <<'PY'
import time
import airsim
client = airsim.MultirotorClient(ip='172.21.192.1', port=45000, timeout_value=15)
client.confirmConnection()
client.reset()
time.sleep(2)
state = client.getMultirotorState()
p = state.kinematics_estimated.position
print(f'airsim_reset pos=({p.x_val:.2f},{p.y_val:.2f},{p.z_val:.2f})')
PY
}

read_z () {
  timeout 6 ros2 topic echo /fmu/out/vehicle_local_position_v1 --once 2>/dev/null \
    | awk '/^z:/{z=$2} /^eph:/{e=$2} END{print z, e}'
}

start_agent_if_needed () {
  if ! pgrep -f 'MicroXRCEAge[n]t' >/dev/null 2>&1; then
    setsid nohup bash scripts/run_agent.sh > "$OUT/agent.log" 2>&1 < /dev/null &
    sleep 3
  fi
}

start_px4_clean () {
  # First start after AirSim reset can produce a bad EKF z; retry without reset.
  for attempt in 1 2 3 4 5; do
    timeout 90 bash scripts/restart_px4_sitl.sh > "$OUT/px4_${attempt}.log" 2>&1 || true
    sleep 2
    read z eph <<<"$(read_z)"
    z="${z:-nan}"; eph="${eph:-nan}"
    echo "  px4 attempt $attempt: z=$z eph=$eph" | tee -a "$SUMMARY"
    case "$z" in nan|"") sleep 2; continue ;; esac
    if awk -v z="$z" -v e="$eph" 'BEGIN{exit !(z+0 > -1.0 && z+0 < 1.0 && e+0 < 1.0)}'; then
      return 0
    fi
    sleep 2
  done
  return 1
}

for i in $(seq 1 "$N"); do
  RUN="$OUT/run${i}"
  mkdir -p "$RUN"
  echo "===== $TARGET run $i/$N ($(date +%H:%M:%S)) =====" | tee -a "$SUMMARY"

  kill_stack
  reset_airsim | tee -a "$SUMMARY"
  start_agent_if_needed
  if ! start_px4_clean; then
    echo "run $i: PX4 EKF z not sane; skip" | tee -a "$SUMMARY"
    continue
  fi

  setsid nohup bash scripts/bringup_legacy.sh > "$RUN/bringup.log" 2>&1 < /dev/null &
  sleep 12
  setsid nohup python3 scripts/flight_supervisor.py --ros-args \
    -p timeout_s:=10.0 -p arm_grace_s:=8.0 > "$RUN/supervisor.log" 2>&1 < /dev/null &
  sleep 2
  setsid nohup bash scripts/run_dino_detector.sh "$PROMPT" > "$RUN/detector.log" 2>&1 < /dev/null &
  sleep 6
  setsid nohup python3 "${_dir}/log_perception.py" > "$RUN/perception.jsonl" 2> "$RUN/perception.err" < /dev/null &
  sleep 3

  FLY_TASK_CONFIRM=1 timeout 450 python3 scripts/fly_task.py \
    --task-json "$TASK" --timeout 420 --execute > "$RUN/mission.log" 2>&1
  rc=$?
  report="$(grep -o 'report_[0-9-]*\.jsonl' "$RUN/mission.log" | tail -1)"
  if [ -n "$report" ] && [ -f "logs/tasks/$report" ]; then
    cp "logs/tasks/$report" "$RUN/report.jsonl"
    cp "logs/tasks/${report%.jsonl}.md" "$RUN/report.md" 2>/dev/null || true
  fi
  echo "run $i: rc=$rc report=${report:-none}" | tee -a "$SUMMARY"

  kill_stack
  sleep 1
done
echo "done: $OUT" | tee -a "$SUMMARY"
