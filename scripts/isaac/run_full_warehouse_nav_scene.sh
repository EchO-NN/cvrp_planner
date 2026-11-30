#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CONFIG_PATH="${SCRIPT_DIR}/full_warehouse_nav_robots.example.json"
OUTPUT_PATH=""

if [[ "${1:-}" != "" && "${1}" != -* ]]; then
  CONFIG_PATH="${1}"
  shift
fi

if [[ "${1:-}" != "" && "${1}" != -* ]]; then
  OUTPUT_PATH="${1}"
  shift
fi

EXTRA_ARGS=("$@")

CMD=(
  bash "${SCRIPT_DIR}/run_isaac.sh" --ros
  "${SCRIPT_DIR}/build_full_warehouse_nav_scene.py"
  "--config"
  "${CONFIG_PATH}"
)

if [[ -n "${OUTPUT_PATH}" ]]; then
  CMD+=("--save-path" "${OUTPUT_PATH}")
fi

if [[ "${#EXTRA_ARGS[@]}" -gt 0 ]]; then
  CMD+=("${EXTRA_ARGS[@]}")
fi

echo "导航场景配置文件: ${CONFIG_PATH}"
if [[ -n "${OUTPUT_PATH}" ]]; then
  echo "输出场景: ${OUTPUT_PATH}"
fi
if [[ "${#EXTRA_ARGS[@]}" -gt 0 ]]; then
  echo "额外参数: ${EXTRA_ARGS[*]}"
fi

exec "${CMD[@]}"
