#!/usr/bin/env bash
set -eo pipefail
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cd "$(dirname -- "${BASH_SOURCE[0]}")"
bash check_setup.sh
pkill -f "gz sim" || true
exec ros2 launch parking.launch.py "$@"
