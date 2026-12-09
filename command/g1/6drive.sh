#!/usr/bin/env bash
mode=drive
if [[ "${1:-}" == --check ]]; then
  mode=check
  shift
fi
case "$#:${1:-}" in
  0:|2:--straight|3:--edge|4:--edge|2:--inspect) ;;
  *) echo 'Usage: 6drive.sh [--check] [--straight DISTANCE_M | --edge MAP_X MAP_Y [GAP_M] | --inspect ROUTE_JSON]' >&2; exit 2 ;;
esac
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"
if [[ $# -eq 0 || "${1:-}" == --inspect ]]; then
  source "$G1_BUILD/pp_devel/setup.bash" --extend
fi
source "$ROOT/bridge_ws/devel/setup.bash" --extend
require_master
exec 9>"$RUNTIME/session.lock"
flock -n 9 || { echo 'Another chassis navigation session is running.' >&2; exit 1; }
exec 8>/tmp/r1d_g1_drive_session.lock
flock -n 8 || { echo 'Another R1-D chassis navigation session is running.' >&2; exit 1; }

bridge="$ROOT/bridge_ws/devel/lib/r1d_bridge/r1d_bridge"
[[ -x "$bridge" ]] || { echo "Missing chassis bridge: $bridge" >&2; exit 2; }
run=$(mktemp -d "$ROOT/bags/r1d-g1-drive.XXXXXX")
echo "G1_DRIVE_DIR=$run"

python3 - "$PROFILE/nav-shadow.yaml" "$run/costmap.yaml" <<'PY'
import sys
import yaml

with open(sys.argv[1]) as source:
    profile = yaml.safe_load(source)['local_costmap']
with open(sys.argv[2], 'w') as target:
    yaml.safe_dump(profile, target)
PY
rosparam load "$run/costmap.yaml" /r1d_g1_guard/costmap

children=()
guard=
cleanup() {
  trap '' INT TERM HUP
  if [[ -n "$guard" ]]; then
    kill -TERM "$guard" 2>/dev/null || true
    wait "$guard" 2>/dev/null || true
  fi
  for pid in "${children[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
setsid python3 -u "$PROFILE/cloud.py" _self_radius:=0.55 9>&- >"$run/cloud.log" 2>&1 &
children+=("$!")
setsid rosrun costmap_2d costmap_2d_node __name:=r1d_g1_guard 9>&- >"$run/costmap.log" 2>&1 &
children+=("$!")
setsid python3 -u "$HERE/drive_guard.py" "$mode" "$bridge" "$run" "$@" 9>&- > >(tee "$run/drive.log") 2>&1 &
guard=$!
wait "$guard"
