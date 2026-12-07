#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"
case "${1:-}" in
  "") rviz=true ;;
  --headless) rviz=false ;;
  *) echo "Usage: 4planner.sh [--headless]" >&2; exit 2 ;;
esac
require_master
require_topic /r1d_calibrated/odom
source "$G1_BUILD/global_devel/setup.bash" --extend
export ROS_PACKAGE_PATH="$SERVICE/planner:$SERVICE/common:$SERVICE/third_party/global_planners:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$SERVICE/third_party/sdf_tools/lib:$ROOT/g1nav/libcompat:$G1_BUILD/global_devel/lib:$LD_LIBRARY_PATH"
state=$(mktemp -d "$ROOT/bags/r1d-g1-preview.XXXXXX")
printf 'G1_RUN_DIR=%s\n' "$state"
exec roslaunch "$HERE/global.launch" profile:="$PROFILE" state:="$state/" rviz:="$rviz" \
  rviz_config:="$HERE/navigation.rviz" nearfield_config:="$ROOT/g1nav/nav_alert_delivery/nearfield/config.yaml"
