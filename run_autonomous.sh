#!/usr/bin/env bash
set -eo pipefail
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ -e /dev/dxg && -z ${GALLIUM_DRIVER:-} && ${LIBGL_ALWAYS_SOFTWARE:-0} != 1 ]]; then
  export GALLIUM_DRIVER=d3d12 MESA_LOADER_DRIVER_OVERRIDE=d3d12
  if (nvidia-smi -L 2>/dev/null || /usr/lib/wsl/lib/nvidia-smi -L 2>/dev/null) | grep -q NVIDIA; then
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  fi
fi
exec ros2 launch parking.launch.py "$@"
