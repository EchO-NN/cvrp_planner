#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

DEFAULT_NAV_STAGE="${SCRIPT_DIR}/generated/full_warehouse_nav_robots.example.usd"
DEFAULT_ROBOT_STAGE="${SCRIPT_DIR}/generated/full_warehouse_robots.example.usd"

if [[ -f "${DEFAULT_NAV_STAGE}" ]]; then
  DEFAULT_STAGE_PATH="${DEFAULT_NAV_STAGE}"
else
  DEFAULT_STAGE_PATH="${DEFAULT_ROBOT_STAGE}"
fi

STAGE_PATH="${1:-${DEFAULT_STAGE_PATH}}"
if [[ ! -f "${STAGE_PATH}" ]]; then
  echo "找不到场景文件: ${STAGE_PATH}" >&2
  exit 1
fi

exec bash "${SCRIPT_DIR}/run_isaac.sh" --ros "${SCRIPT_DIR}/open_warehouse_scene.py" \
  --stage "${STAGE_PATH}" \
  --enable-ros-bridge \
  --publish-without-verification \
  --play "${@:2}"
