#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

exec bash "${SCRIPT_DIR}/run_isaac.sh" "${SCRIPT_DIR}/export_scene_occupancy_map.py" \
  --stage "${SCRIPT_DIR}/generated/full_warehouse_nav_robots.example.usd" \
  --output-image "${REPO_ROOT}/cvrp_planner/maps/full_warehouse_native_map.pgm" \
  --output-yaml "${REPO_ROOT}/cvrp_planner/maps/full_warehouse_native_map.yaml" \
  --output-params "${SCRIPT_DIR}/generated/full_warehouse_native_map.params.yaml" \
  --output-meta "${SCRIPT_DIR}/generated/full_warehouse_native_map.meta.json" \
  --exclude-robots \
  "$@"
