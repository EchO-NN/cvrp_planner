#!/usr/bin/env bash
# Run the standalone interpreter without inheriting another Python or ROS installation.
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${ISAAC_SIM_ROOT:-${HOME}/isaacsim/_build/linux-x86_64/release}"
if [[ -z "${ISAAC_SIM_ROOT:-}" && ! -x "${isaac_root}/python.sh" ]]; then
  isaac_root="${HOME}/isaac-sim-standalone-5.1.0-linux-x86_64"
fi
if [[ ! -x "${isaac_root}/python.sh" ]]; then
  echo "请将 ISAAC_SIM_ROOT 设为包含 python.sh 的 Isaac Sim 目录。" >&2
  exit 1
fi

# Optional project-local wheels for incomplete standalone Python distributions.
extras=()
if [[ -d "${script_dir}/generated/.python" ]]; then
  extras+=("PYTHONPATH=${script_dir}/generated/.python")
fi
if [[ "${1:-}" == "--ros" ]]; then
  shift
  lib="${isaac_root}/exts/isaacsim.ros2.bridge/humble/lib"
  [[ -d "${lib}" ]] || { echo "找不到 Humble bridge: ${lib}" >&2; exit 1; }
  extras+=("ROS_DISTRO=humble" "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
           "LD_LIBRARY_PATH=${lib}")
fi
exec env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u PYTHONHOME -u PYTHONPATH \
  -u LD_LIBRARY_PATH -u AMENT_PREFIX_PATH -u ROS_DISTRO "${extras[@]}" \
  "${isaac_root}/python.sh" "$@"
