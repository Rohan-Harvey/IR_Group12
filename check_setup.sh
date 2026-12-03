#!/usr/bin/env bash
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash 2>/dev/null
missing=()
command -v ros2 >/dev/null || missing+=(ros-jazzy-ros-base)
command -v gz >/dev/null || missing+=(ros-jazzy-ros-gz)
for pkg in ros_gz_sim:ros-jazzy-ros-gz ros_gz_bridge:ros-jazzy-ros-gz slam_toolbox:ros-jazzy-slam-toolbox \
           rviz2:ros-jazzy-rviz2 robot_state_publisher:ros-jazzy-robot-state-publisher; do
  ros2 pkg prefix "${pkg%%:*}" >/dev/null 2>&1 || missing+=("${pkg#*:}")
done
for module in numpy:python3-numpy scipy:python3-scipy matplotlib:python3-matplotlib; do
  python3 -c "import ${module%%:*}" 2>/dev/null || missing+=("${module#*:}")
done
if (( ${#missing[@]} )); then
  echo "Missing: $(printf '%s\n' "${missing[@]}" | sort -u | tr '\n' ' ')"
  echo "Install with: sudo apt install $(printf '%s\n' "${missing[@]}" | sort -u | tr '\n' ' ')"
  exit 1
fi
