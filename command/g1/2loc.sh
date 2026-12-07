#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"
case "$#" in
  0) set -- 0 0 -18 ;;
  3) ;;
  *) echo "Usage: 2loc.sh [X Y BASE_YAW_DEG] (default: A, facing B)" >&2; exit 2 ;;
esac
seed=$(python3 - "$@" <<'PY'
import json
import math
import sys

x, y, yaw = map(float, sys.argv[1:])
if not all(math.isfinite(v) for v in (x, y, yaw)) or not -360 <= yaw <= 360:
    sys.exit("Expected finite x, y and yaw in degrees")
heading = math.radians(yaw)
imu_x = x - 0.13075385 * math.cos(heading) + 0.01650427 * math.sin(heading)
imu_y = y - 0.13075385 * math.sin(heading) - 0.01650427 * math.cos(heading)
print(json.dumps([imu_x, imu_y, 0.18, 0, 0, yaw + 27.5]))
PY
)
source "$RUNTIME/ws/devel/setup.bash" --extend
require_master
require_topic /unilidar/cloud
rosparam load "$PROFILE/relocation.yaml"
rosparam set /lio/map/save_map false
map_dir=$(realpath --relative-to="$RUNTIME/ws/src/super_lio" "$PROFILE")
rosparam set /lio/map/save_map_dir "$map_dir"
rosparam set /lio/relocation/update_map false
rosparam set /lio/relocation/init_pose "$seed"
exec "$RUNTIME/ws/devel/lib/super_lio/relocation_node" __name:=r1d_g1_localization
