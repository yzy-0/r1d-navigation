#!/usr/bin/env bash
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
RUNTIME="$ROOT/nav_runtime"
PROFILE="$RUNTIME/profile"
SERVICE="$ROOT/ws_g1nav/src/service_robot"
PP="$ROOT/ws_g1nav/src/pp_planner/src/pp-Planner-main/src/planner"
G1_BUILD="$ROOT/g1nav/nav_alert_delivery/build"
LEGACY_MASTER=http://127.0.0.1:11311
G1_PORT=11412

source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI="http://127.0.0.1:$G1_PORT" ROS_IP=127.0.0.1
unset ROS_HOSTNAME

require_master() {
  timeout 3 rosparam list >/dev/null 2>&1 ||
    { echo "Start 1lidar.sh in another terminal first." >&2; exit 1; }
}

require_topic() {
  local name="$1"
  timeout 35 rostopic echo -n 1 "$name/header" >/dev/null ||
    { printf 'Waiting for topic failed: %s\n' "$name" >&2; exit 1; }
}
