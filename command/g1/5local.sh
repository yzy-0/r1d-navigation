#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/environment.sh"
require_master
require_topic /r1d_calibrated/odom
require_topic /map_pointcloud
require_topic /map
source "$G1_BUILD/pp_devel/setup.bash" --extend
export ROS_PACKAGE_PATH="$PP/plan_manage:$PP/bspline_opt:$PP/path_searching:$PP/plan_env:$PP/traj_utils:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$G1_BUILD/pp_devel/lib:$LD_LIBRARY_PATH"
exec roslaunch "$HERE/local.launch"
