#!/usr/bin/env bash
set -eo pipefail

usage() {
  printf '%s\n' 'Usage: start_navigation.sh [--check | --preview] [--full] [X Y BASE_YAW_DEG]'
  printf '%s\n' 'Default seed: A, facing toward B (0.0, 0.0, -18 degrees).'
  printf '%s\n' '--check checks stationary localization. --preview also opens RViz and plans.'
  printf '%s\n' '--full enables the one-way map route to B.'
}

mode=drive
route=short
while [[ "${1:-}" == --* || "${1:-}" == -h ]]; do
  case "$1" in
    --help|-h) usage; exit 0 ;;
    --check) mode=check ;;
    --preview) mode=preview ;;
    --full) route=full ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done
case "$#" in
  0) set -- 0 0 -18 ;;
  3) ;;
  *) usage >&2; exit 2 ;;
esac
seed=("$@")
seed_parameter=$(python3 - "${seed[@]}" <<'PY'
import math
import sys
import json

x, y, yaw = map(float, sys.argv[1:])
if not all(math.isfinite(a) for a in (x, y, yaw)) or not -360 <= yaw <= 360:
    sys.exit("Invalid map seed. Supply x, y and base yaw in degrees.")
heading = math.radians(yaw)
# The relocation seed is for the IMU. The arguments describe base_link.
imu_x = x - 0.13075385 * math.cos(heading) + 0.01650427 * math.sin(heading)
imu_y = y - 0.13075385 * math.sin(heading) - 0.01650427 * math.cos(heading)
print(json.dumps([imu_x, imu_y, 0.18, 0, 0, yaw + 27.5]))
PY
)
if [[ "$mode" != check && -z "${DISPLAY:-}" ]]; then
  printf '%s\n' 'Open this script from a terminal in the NoMachine desktop.' >&2
  exit 2
fi

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"
runtime="$root/nav_runtime"
profile="$runtime/profile"
bridge="$root/bridge_ws/devel/lib/r1d_bridge/r1d_bridge"
lio="$runtime/ws/devel/lib/super_lio/relocation_node"
legacy_master=http://127.0.0.1:11311
port=11402
source /opt/ros/noetic/setup.bash
source "$runtime/ws/devel/setup.bash" --extend
source "$root/bridge_ws/devel/setup.bash" --extend
for component in "$lio" "$bridge" "$runtime/r1d_state_feedback" "$here/navigation_session.py"; do
  [[ -f "$component" ]] || { printf 'Missing component: %s\n' "$component" >&2; exit 2; }
done
timeout 4 env ROS_MASTER_URI="$legacy_master" rostopic info /unilidar/cloud >/dev/null
timeout 4 env ROS_MASTER_URI="$legacy_master" rostopic info /unilidar/imu >/dev/null

exec 9>"$runtime/session.lock"
flock -n 9 || { printf '%s\n' 'A navigation session is already running.' >&2; exit 1; }
python3 - "$port" <<'PY'
import socket
import sys

with socket.socket() as sock:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", int(sys.argv[1])))
PY
export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_IP=127.0.0.1
unset ROS_HOSTNAME
run=$(mktemp -d "$root/bags/r1d-navigation.XXXXXX")
export ROS_LOG_DIR="$run/ros"
mkdir -p "$ROS_LOG_DIR"
printf 'TEST_DIR=%s\n' "$run"

children=()
recorder=
controller=
cleanup() {
  trap '' INT TERM HUP
  if [[ -n "$controller" ]]; then
    kill -INT "$controller" 2>/dev/null || true
    wait "$controller" 2>/dev/null || true
  fi
  if [[ -n "$recorder" ]]; then
    kill -INT -- "-$recorder" 2>/dev/null || true
    wait "$recorder" 2>/dev/null || true
  fi
  for pid in "${children[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
  for pid in "${children[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
start() {
  local name="$1"
  shift
  setsid "$@" 9>&- >"$run/$name.log" 2>&1 &
  children+=("$!")
}
start master roscore -p "$port"
for attempt in {1..25}; do
  if timeout 1 rosparam list >/dev/null 2>&1; then break; fi
  sleep .2
done

rosparam load "$profile/relocation.yaml"
rosparam set /lio/map/save_map false
map_dir=$(realpath --relative-to="$runtime/ws/src/super_lio" "$profile")
rosparam set /lio/map/save_map_dir "$map_dir"
rosparam set /lio/relocation/update_map false
rosparam set /lio/relocation/init_pose "$seed_parameter"
start lio "$lio" __name:=r1d_nav_relocation
start base python3 -u "$profile/base_pose.py" "$profile/extrinsics.yaml"
start sensors bash "$profile/link.sh" "$profile"
start cloud python3 -u "$profile/cloud.py" _self_radius:=0.55
start feedback "$runtime/r1d_state_feedback" _iface:=eth10 _gear_vmax:=1.0
start map rosrun map_server map_server "$profile/map.yaml"

rosparam load "$profile/nav-shadow.yaml" /move_base
rosparam load "$here/navigation_parameters.yaml" /move_base
start move rosrun move_base move_base __name:=move_base /cmd_vel:=/r1d_nav/planner_cmd \
  /move_base_simple/goal:=/r1d_nav/internal_simple_goal
if [[ "$mode" != check ]]; then
  setsid /opt/ros/noetic/lib/rosbag/record __name:=r1d_nav_bag --chunksize 256 \
    -O "$run/navigation.bag" /map /tf /r1d_calibrated/odom /r1d_nav/odom \
    /r1d_feedback/twist /r1d_nav/planner_cmd /r1d_nav/chassis_cmd /r1d_nav/rviz_goal \
    /move_base/status /move_base/result /move_base/NavfnROS/plan \
    /move_base/DWAPlannerROS/local_plan /move_base/local_costmap/costmap \
    9>&- >"$run/record.log" 2>&1 &
  recorder=$!
fi

python3 -u "$here/navigation_session.py" "$run" "$profile/navigation.rviz" "$bridge" \
  "$mode" "$route" "${seed[@]}" 9>&- > >(tee "$run/result.log") 2>&1 &
controller=$!
set +e
wait "$controller"
result=$?
controller=
exit "$result"
