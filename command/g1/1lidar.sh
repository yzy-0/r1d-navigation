#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"

exec 9>"$RUNTIME/g1-preview.lock"
flock -n 9 || { echo "G1 preview lidar stage already running." >&2; exit 1; }

children=()
cleanup() {
  trap '' INT TERM HUP
  for pid in "${children[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

legacy_topic() {
  timeout 4 env ROS_MASTER_URI="$LEGACY_MASTER" rostopic info "$1" |
    awk '/Publishers:/ {publisher=1; next} /Subscribers:/ {publisher=0} publisher && /^[ ]+\*/ {found=1} END {exit !found}'
}

if ! legacy_topic /unilidar/cloud; then
  setsid env ROS_MASTER_URI="$LEGACY_MASTER" bash "$ROOT/command/1lidar.sh" &
  children+=("$!")
  for attempt in {1..20}; do
    if legacy_topic /unilidar/cloud; then break; fi
    sleep .5
  done
fi
legacy_topic /unilidar/cloud
legacy_topic /unilidar/imu

if timeout 3 rosparam list >/dev/null 2>&1; then
  echo "ROS master port $G1_PORT is already in use." >&2
  exit 1
fi
setsid roscore -p "$G1_PORT" &
children+=("$!")
for attempt in {1..24}; do
  if timeout 1 rosparam list >/dev/null 2>&1; then break; fi
  sleep .25
done
require_master

echo "G1 preview master ready on port $G1_PORT, forwarding L2 cloud and IMU."
setsid bash "$PROFILE/link.sh" "$PROFILE" &
children+=("$!")
wait -n
