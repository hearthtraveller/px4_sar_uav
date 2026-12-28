#!/usr/bin/env bash
# 启动 ROS 原生 DINO 目标检测器（不再直连 AirSim）。
#
# 用法：
#   scripts/run_dino_detector.sh "orange ball"
#   scripts/run_dino_detector.sh "cone" 0.4 0.3
#
# 环境变量：
#   TARGET_PROMPTS    逗号分隔的多个 prompt，例如 "orange ball,cone"；
#                     设置后覆盖第一个参数，每个 prompt 独立跑 DINO
#   BEST_LABEL        /perception/best 只发布该 label（空=最高分）
#   MAX_WORLD_UP_M    目标世界高度上限，默认 6.0 m；0=关闭（场景目标均低于 6 m）
#   DINO_URL          默认 http://127.0.0.1:18082/detect
#   MIN_SCORE         默认 0.4
#   BOX_THRESHOLD     默认 0.4（传给 DINO）
#   MAX_AREA_RATIO    默认 0.5（近距目标可超 0.25；墙由长宽比/语义复核再拦）
#   VERIFY_BACKEND    默认 qwen（新 track 首次确认时做语义复核；none 关闭）
#   ALLOW_BOTTOM_PEOPLE  默认 false，实验性下缘人体候选，要求 Qwen 正向复核
#   COMPACT_PEOPLE_VERIFY  默认 false，人员仅要求 Qwen 返回判断和置信度
#   MAX_INPUT_AGE_S    推理前丢弃超过此年龄的图像，默认 0.0 关闭
#   STATIC_MANNEQUIN    仅静态仿真假人按水平位置关联，默认 false
#   QWEN_URL          默认 http://127.0.0.1:18081/v1/chat/completions
#   QWEN_TIMEOUT      默认 3.0 s
#
# 依赖：ROS 栈已启动（/airsim_camera/image、/airsim_camera/depth、
#       /fmu/out/vehicle_local_position_v1）。本脚本只启动检测器，不起飞。
set -euo pipefail

_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${_dir}/env.sh" >/dev/null 2>&1

prompt="${1:-orange ball}"
target_prompts="${TARGET_PROMPTS:-${prompt}}"
best_label="${BEST_LABEL:-}"
max_world_up="${MAX_WORLD_UP_M:-6.0}"
min_score="${2:-${MIN_SCORE:-0.4}}"
box_threshold="${3:-${BOX_THRESHOLD:-0.4}}"
dino_url="${DINO_URL:-http://127.0.0.1:18082/detect}"
max_area_ratio="${MAX_AREA_RATIO:-0.5}"
verify_backend="${VERIFY_BACKEND:-qwen}"
qwen_url="${QWEN_URL:-http://127.0.0.1:18081/v1/chat/completions}"
qwen_timeout="${QWEN_TIMEOUT:-3.0}"
best_label_args=()
if [ -n "${best_label}" ]; then
  best_label_args=(-p "best_label:=${best_label}")
fi

exec ros2 run perception victim_detector --ros-args \
  -p detector:=dino \
  -p target_prompt:="${prompt}" \
  -p target_prompts:="${target_prompts}" \
  "${best_label_args[@]}" \
  -p max_world_up_m:="${max_world_up}" \
  -p dino_url:="${dino_url}" \
  -p min_score:="${min_score}" \
  -p dino_box_threshold:="${box_threshold}" \
  -p max_bbox_area_ratio:="${max_area_ratio}" \
  -p reject_clipped_bbox:=true \
  -p allow_bottom_people:="${ALLOW_BOTTOM_PEOPLE:-false}" \
  -p compact_people_verify:="${COMPACT_PEOPLE_VERIFY:-false}" \
  -p max_input_age_s:="${MAX_INPUT_AGE_S:-0.0}" \
  -p use_bbox_depth_mode:=true \
  -p verify_backend:="${verify_backend}" \
  -p qwen_url:="${qwen_url}" \
  -p qwen_verify_timeout_s:="${qwen_timeout}" \
  -p track_confirm_hits:=3 \
  -p track_gate_m:=2.5 \
  -p static_mannequin:="${STATIC_MANNEQUIN:-false}" \
  -p track_ttl_s:=4.0 \
  -p best_topic:=/perception/best \
  -p best_meta_topic:=/perception/best_meta \
  -p detections_topic:=/perception/detections \
  -p tracks_topic:=/perception/tracks \
  -p health_topic:=/perception/health
