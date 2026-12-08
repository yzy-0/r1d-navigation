# R1-D 移植说明

## 运行链路

L2 驱动 → Super-LIO 定位 → 底盘坐标系与障碍点云 → G1 全局规划 → G1 局部 B 样条轨迹 → R1-D 路径跟踪与扫掠检查 → R1-D DDS 底盘。G1 规划器和 RViz 使用 ROS 1 Noetic。G1 的速度预览和 R1-D 实车命令走不同话题，实车桥接入口是第 6 步。

- 雷达安装记录以 `base_link` 为参考，现场提供的平移为 `(-133.184, -0.016, -47.115) mm`，pitch 为 `-30°`，roll 和 yaw 为 `0°`。这是装配测量。定位使用的 IMU 外参与变换方向见 [离线标定候选](../bridge/r1d_l2_extrinsics_candidate.yaml)，安装值和 IMU 外参应分别核对。
- 定位输出 `/r1d_calibrated/odom`。局部规划输出 `/planning/bspline`，R1-D 实车命令发布到 `/r1d_g1/chassis_cmd`。
- 现场使用共用场地地图时，应将静态占据图、定位点云、初始位姿及 RViz 固定帧对齐到同一地图坐标系。新场地需要准备配套地图和初始位姿。

## 部署

目标环境采用 Ubuntu 20.04、ROS 1 Noetic 和 R1-D 上的 `~/ros_pkg_r1d` 目录布局。安装前核对 [运行路径](../command/g1/environment.sh)、地图及定位 profile、DDS 网卡和当前档位。将本仓库的 `command/` 同步到机器人工作区的同名目录，保留脚本相对路径。将 `bridge/` 中的 ROS 包放入底盘桥 catkin 工作区，按其 [CMake 构建定义](../bridge/CMakeLists.txt) 准备 Unitree SDK 头文件和库并构建。第 6 步使用的可执行文件路径由 [6drive.sh](../command/g1/6drive.sh) 指定。

G1 规划源码和对应二进制由部署环境提供。重规划补丁以 R1-D 现用的 G1 `plan_manage` 版本为基线，在该包目录先运行 `git apply --check /path/to/r1d_guard_replan.patch`，通过后应用并重编 `scan_planner_node`。已有现场副本可能使用 CRLF，先在构建副本统一换行。现有规划库采用 OpenCV 4.2，编译与链接也应使用同版本，部署前用 `ldd -r` 检查缺失或未解析的符号。第 5 步需要加载重编的局部规划器才能响应受阻反馈。

## NoMachine 六终端

在机器人端依次启动以下步骤，每步使用独立终端。第 6 步先用 `--check` 核对输入和命令通道，看到 `G1_DRIVE_CHECK_OK` 再正式启动。等待 `G1_DRIVE_READY` 后，在 RViz 发送新的 `2D Nav Goal`。

```bash
bash ~/ros_pkg_r1d/command/g1/1lidar.sh
bash ~/ros_pkg_r1d/command/g1/2loc.sh
bash ~/ros_pkg_r1d/command/g1/3output.sh
bash ~/ros_pkg_r1d/command/g1/4planner.sh
bash ~/ros_pkg_r1d/command/g1/5local.sh
bash ~/ros_pkg_r1d/command/g1/6drive.sh --check
bash ~/ros_pkg_r1d/command/g1/6drive.sh
```

仅更新底盘保护时，重启第 6 步即可。更新局部规划器时，先停第 6 步、再停第 5 步，然后按第 5、6 步顺序重启。

## 绕行与停车

- 清晰直线路段的巡航目标为 **0.25 m/s**。急弯、终点对齐或近场受阻时允许降速。
- 平移扫掠的基础包络半径为 **0.30 m**。零线速原地转向使用以轮轴中心为圆心的 **0.35 m** 半径，按占用格边界检查。R1-D 官方碰撞模型距轮轴中心最远约 **0.322 m**，轮轴中心位于 `base_link` 后方 **0.037284 m**。2026-12-08 回程日志中的 186 个首个命中格均在修正后的包络之外，同一停车位置采到的 23 帧完整栅格均通过转向检查。实车导航转向待复测。
- 正常请求按动态制动距离和 **0.30 m** 的最小前向扫掠距离检查。若局部占用格拦住当前轨迹的前进请求，底盘停稳且转向扫掠有净空时，可以先原地对准轨迹，日志记录 `G1_TURN_AFTER_SWEEP`。短程复核沿原曲率执行，速度上限为 **0.10 m/s**，已经低于该速度的受阻弯道也会复核。复核距离按制动模型计算，下限为 **0.12 m**，实测运动扫掠独立检查。
- 确认局部占用格持续拦截约 **0.35 s** 后，保护节点通过 `/r1d_g1/guard_replan` 通知 G1。规划器按当前目标和轨迹身份核对消息，复用原有的受阻重规划。受阻满 **3 s** 时记录超时，仍需经过扫掠检查才能恢复运动。

## 验收与排查

在 `~/ros_pkg_r1d/bags/r1d-g1-drive.*/drive.log` 检查 `G1_TRACKER_DIAG` 和 `G1_SWEEP_DIAG`。跟踪诊断在状态切换、轨迹变化或发布的角速度反向时立即记录，转向及距目标 **0.50 m** 内约每 **0.20 s** 采样，其余跟踪阶段约每秒采样。记录包含目标与锁定航向误差、跟踪器请求、保护输出、实际发布指令、DDS 反馈及定位推算的角速度。扫掠诊断记录占用格、低速或转向复核和最终输出速度。`G1_REPLAN_REQUEST`、`G1_REPLAN_BLOCKED`、`G1_RESUME` 及局部规划器的 `[R1D_GUARD_REPLAN] accepted` 可按轨迹编号核对。

直行模式的航向补偿按实际请求和底盘反馈计算扫掠，同时检查前方停车区域。触发时，`G1_STRAIGHT_SWEEP_DIAG` 记录位姿、指令、反馈和触发项。

已有现场运行记录显示 R1-D 到达过 11.116 m 规划路线的目标，停车点距目标约 0.102 m。这发生在最新绕行修复之前。之后用 61 号轨迹日志重建的 53 个单格场景中，新参数的低速重试均避开原记录命中格，另外核对了正前方障碍和实测速度扫掠仍会拦截。真实动态绕行和 3 秒内重规划响应仍需实车验收。用纸箱记录受阻、规划器接收、新轨迹和恢复输出的时间。

出现 `IMU coverage lost` 时应核查雷达与 IMU 时间戳、覆盖区间及重定位状态。此问题应与代价地图拦截分别排查。
