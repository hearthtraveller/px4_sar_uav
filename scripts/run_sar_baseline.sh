#!/usr/bin/env bash
# 重复 SAR 搜索基线：栈已启动（下视相机 + coverage + offboard）。
# 每轮重启检测器，跑 search + 360 scan，保存报告/findings/heatmap。
# 用法：scripts/run_sar_baseline.sh <cone|orange> <N>
set -uo pipefail

_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${_dir}/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source "${_dir}/env.sh" >/dev/null 2>&1

TARGET="${1:-cone}"
N="${2:-1}"
case "$TARGET" in
  cone)
    TASK="examples/tasks/sar_baseline_cone.json"
    PROMPT="cone"
    MAX_WORLD_UP="3.0"
    ;;
  orange)
    TASK="examples/tasks/sar_baseline_orange.json"
    PROMPT="orange ball"
    MAX_WORLD_UP="5.5"
    ;;
  area6)
    TASK="examples/tasks/sar_area6_cone.json"
    PROMPT="cone"
    MAX_WORLD_UP="3.0"
    ;;
  area8)
    TASK="examples/tasks/sar_area8_cone.json"
    PROMPT="cone"
    MAX_WORLD_UP="3.0"
    ;;
  *)
    echo "usage: $0 <cone|orange|area6|area8> <N>" >&2
    exit 2
    ;;
esac

if ! ros2 node list 2>/dev/null | grep -q '/offboard_bridge'; then
  echo "[sar-baseline] 未检测到 /offboard_bridge；请先启动栈" >&2
  exit 2
fi

STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="${ROOT}/logs/stability/sar_${TARGET}_${STAMP}"
mkdir -p "$OUT"
SUMMARY="$OUT/summary.txt"
echo "target=$TARGET n=$N task=$TASK out=$OUT" | tee "$SUMMARY"

kill_detector () {
  pkill -f 'install/perception/lib/perception/victim_detecto[r]' 2>/dev/null || true
  pkill -f 'ros2 run perception victim_detecto[r]' 2>/dev/null || true
  sleep 2
}

wait_health () {
  for _ in $(seq 1 20); do
    if timeout 3 ros2 topic echo /perception/health --once 2>/dev/null \
        | grep -q '"state": "ok"'; then
      return 0
    fi
    sleep 1
  done
  return 1
}

for i in $(seq 1 "$N"); do
  RUN="$OUT/run${i}"
  mkdir -p "$RUN"
  echo "===== $TARGET run $i/$N ($(date +%H:%M:%S)) =====" | tee -a "$SUMMARY"

  kill_detector
  MAX_WORLD_UP_M="$MAX_WORLD_UP" setsid nohup \
    bash scripts/run_dino_detector.sh "$PROMPT" \
    > "$RUN/detector.log" 2>&1 < /dev/null &
  if ! wait_health; then
    echo "run $i: detector not ready; skip" | tee -a "$SUMMARY"
    continue
  fi

  FLY_TASK_CONFIRM=1 timeout 450 python3 scripts/fly_task.py \
    --task-json "$TASK" --timeout 420 --execute --proxy-target \
    > "$RUN/mission.log" 2>&1
  rc=$?

  report="$(grep -o 'report_[0-9-]*\.jsonl' "$RUN/mission.log" | tail -1)"
  task_id=""
  if [ -n "$report" ] && [ -f "logs/tasks/$report" ]; then
    task_id="${report#report_}"
    task_id="${task_id%.jsonl}"
    cp "logs/tasks/$report" "$RUN/report.jsonl"
    cp "logs/tasks/${report%.jsonl}.md" "$RUN/report.md" 2>/dev/null || true
    cp "logs/tasks/task_${task_id}.json" "$RUN/task.json" 2>/dev/null || true
    cp "logs/findings/findings_${task_id}.json" "$RUN/findings.json" 2>/dev/null || true
  fi
  latest_heatmap="$(ls -t logs/coverage/coverage_*.png 2>/dev/null | head -1)"
  if [ -n "$latest_heatmap" ]; then
    cp "$latest_heatmap" "$RUN/coverage.png" 2>/dev/null || true
  fi
  echo "run $i: rc=$rc report=${report:-none} task_id=${task_id:-none}" | tee -a "$SUMMARY"
  kill_detector
done

echo "done: $OUT" | tee -a "$SUMMARY"
