#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash

if [[ $# -gt 1 ]]; then
  echo 'Usage: bash run_dispatch.sh [log-directory]' >&2
  exit 2
fi
export GZ_PARTITION="stacker-dispatch-$(cat /proc/sys/kernel/random/uuid)"
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export SDF_PATH="$PWD/models${SDF_PATH:+:$SDF_PATH}"
export ROS_DOMAIN_ID="${STACKER_ROS_DOMAIN_ID:-$((10 + RANDOM % 85))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
export PYTHONDONTWRITEBYTECODE=1

log_dir="${1:-$(mktemp -d "${TMPDIR:-/tmp}/stacker-stage14.XXXXXX")}"
mkdir -p "$log_dir"
log_dir="$(realpath "$log_dir")"
printf '%s\n' "$GZ_PARTITION" > "$log_dir/gz-partition.txt"
export ROS_LOG_DIR="$log_dir/ros"
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start() {
  local name="$1"
  shift
  setsid "$@" >"$log_dir/$name.log" 2>&1 &
  pids+=("$!")
}

echo "Process logs: $log_dir"
echo "Local ROS domain: $ROS_DOMAIN_ID"
scenario_mode="${STACKER_SCENARIO:-unified}"
if [[ "$scenario_mode" != unified && "$scenario_mode" != preplaced ]]; then
  echo "STACKER_SCENARIO must be unified or preplaced." >&2
  exit 2
fi
python3 tools/build_scenario.py "$scenario_mode" "$log_dir"

if [[ "${STACKER_GUI:-0}" == 1 ]]; then
  start gazebo gz sim -r "$log_dir/scenario.sdf"
  start rviz rviz2 -d config/warehouse.rviz --ros-args -p use_sim_time:=true
else
  start gazebo env -u DISPLAY gz sim -s -r --headless-rendering "$log_dir/scenario.sdf"
fi

start bridge ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$PWD/config/bridge.yaml"
start lidar-tf ros2 run tf2_ros static_transform_publisher --x .34 --z 1.06 --frame-id base_link --child-frame-id lidar_link
start camera-tf ros2 run tf2_ros static_transform_publisher --x .427 --z .827 --roll -1.80079632679 --yaw -1.57079632679 --frame-id base_link --child-frame-id camera_optical_frame
start adapter python3 tools/nav_adapter.py
start aruco python3 tools/aruco_detector.py

if ! timeout 45s ros2 topic echo --once /stacker/scan sensor_msgs/msg/LaserScan \
    --qos-reliability best_effort >/dev/null; then
  echo "No live LiDAR before Nav2 startup. See $log_dir/gazebo.log and bridge.log." >&2
  exit 1
fi

start nav2 ros2 launch "$PWD/config/nav2.launch.py" map:="$log_dir/warehouse-map.yaml"
python3 -u dashboard/dispatch.py "$log_dir" 2>&1 | tee "$log_dir/dispatch.log"
