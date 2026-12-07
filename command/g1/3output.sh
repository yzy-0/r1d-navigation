#!/usr/bin/env bash
gear_vmax="${1:-1.0}"
if [[ $# -gt 1 || ! "$gear_vmax" =~ ^(0\.5|1\.0|1\.5)$ ]]; then
  echo 'Usage: 3output.sh [0.5|1.0|1.5]' >&2
  exit 2
fi
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"
source "$ROOT/bridge_ws/devel/setup.bash" --extend
require_master
require_topic /lio/odom
exec 9>"$RUNTIME/session.lock"
flock -n 9 || { echo 'Stop the chassis navigation session before changing feedback.' >&2; exit 1; }

children=()
cleanup() {
  trap '' INT TERM HUP
  for pid in "${children[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
start() {
  setsid "$@" 9>&- &
  children+=("$!")
}
start python3 -u "$PROFILE/base_pose.py" "$PROFILE/extrinsics.yaml"
start python3 -u "$HERE/obstacle_filter.py"
start rosrun r1d_bridge cloud_ground_filter __name:=r1d_g1_cloud \
  _input:=/lio/cloud_world _odom:=/r1d_calibrated/odom _output:=/r1d_g1/obstacles_raw \
  _z_cut:=0.12 _z_max:=1.35 _self_radius:=0.55 _z_project:=0.30
start "$RUNTIME/r1d_state_feedback" __name:=r1d_g1_feedback _iface:=eth10 _gear_vmax:="$gear_vmax"
require_topic /r1d_feedback/twist
exec 9>&-
wait -n
