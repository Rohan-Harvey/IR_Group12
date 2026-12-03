#!/usr/bin/env bash
[[ -n ${ROS_DISTRO:-} ]] || source /opt/ros/jazzy/setup.bash
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
bash check_setup.sh || exit 1
repeats=${1:-2}
out=${2:-results/trials}
extra=("${@:3}")
world=${WORLD:-parking_lot}
reference=evaluation/reference.json
[[ $world == parking_lot ]] || reference=evaluation/reference_$world.json
mkdir -p "$out"
starts=$(python3 -c 'import json, sys; [print(s["name"], s["x"], s["y"], s["yaw"]) for s in json.load(open(sys.argv[1]))["starts"] if s["name"] in sys.argv[2].split() or not sys.argv[2]]' "$reference" "${STARTS:-}")
people=$(python3 -c 'import json, sys; print(",".join(p["name"] for p in json.load(open(sys.argv[1]))["people"]))' "$reference")
topics=(/evaluation/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry)
for name in ${people//,/ }; do topics+=("/evaluation/$name@nav_msgs/msg/Odometry[gz.msgs.Odometry"); done
while read -r name x y yaw; do
  for i in $(seq 1 "$repeats"); do
    dir=$out/${name}_$i
    [[ -f $dir/result.json ]] && continue
    rm -rf "$dir"; mkdir -p "$dir"
    pkill -f "gz sim" || true
    echo "$dir"
    setsid ros2 launch parking.launch.py gui:=false rviz:=false log_dir:="$dir" x:="$x" y:="$y" yaw:="$yaw" world:="$world" "${extra[@]}" \
      > "$dir/launch.log" 2>&1 < /dev/null &
    mission=$!
    sleep 4
    setsid ros2 run ros_gz_bridge parameter_bridge "${topics[@]}" \
      --ros-args -p use_sim_time:=true > "$dir/truth.log" 2>&1 < /dev/null &
    bridge=$!
    setsid python3 evaluation/record_truth.py --ros-args -p log_dir:="$dir" -p people:="$people" >> "$dir/truth.log" 2>&1 < /dev/null &
    recorder=$!
    for _ in $(seq 1 1200); do
      sleep 2
      [[ -f $dir/result.json ]] && break
    done
    sleep 3
    kill -INT -$mission -$bridge -$recorder 2>/dev/null
    sleep 4
    kill -9 -$mission -$bridge -$recorder 2>/dev/null
    pkill -9 -f "gz sim" || true
    sleep 3
  done
done <<< "$starts"
WORLD=$world python3 evaluation/analyse.py "$out"
