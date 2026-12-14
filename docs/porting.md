# R1-D 移植说明

## 运行链路

L2 驱动 → Super-LIO 定位 → 底盘坐标系与障碍点云 → G1 全局规划 → G1 局部 B 样条轨迹 → R1-D 路径跟踪与扫掠检查 → R1-D DDS 底盘。G1 规划器和 RViz 使用 ROS 1 Noetic。G1 的速度预览和 R1-D 实车命令走不同话题，实车桥接入口是第 6 步。

- 雷达安装记录以 `base_link` 为参考，现场提供的平移为 `(-133.184, -0.016, -47.115) mm`，pitch 为 `-30°`，roll 和 yaw 为 `0°`。这是装配测量。定位使用的 IMU 外参与变换方向见 [离线标定候选](../bridge/r1d_l2_extrinsics_candidate.yaml)，安装值和 IMU 外参应分别核对。
- 定位输出 `/r1d_calibrated/odom`。局部规划输出 `/planning/bspline`，R1-D 实车命令发布到 `/r1d_g1/chassis_cmd`。
- 现场验证表明，R1-D DDS 的 `angular.z` 正值对应物理右转，与 ROS 正偏航左转相反。`r1d_bridge` 下发前必须反转符号；`/r1d_feedback/twist` 保留 DDS 原始反馈符号，由底盘保护逻辑转换后再用于 ROS 运动判断。
- 普通导航与巡检结束对准都在终点附近停车后低速原地转向。普通导航对齐在 **0.25 m** 内开始，只有持续漂出 **0.45 m** 才退出，终点微调角速度最低 **0.04 rad/s**，用于降低位置轻微波动引起的追路径/终点对齐反复切换和转向过冲。
- 全局代价地图的候选修复采用与底盘扫掠检查一致的矩形包络，前伸 **0.260 m**、后伸 **0.335 m**、半宽 **0.264 m**，包络已包含余量，`footprint_padding` 设为 **0**。2026-12-09 现场起点被 **0.35 m** 圆形模型生成的内切膨胀格包围，触发 `Failed to get a plan`。矩形配置已完成离线回归，尚待部署及同起终点规划复测。
- 现场使用共用场地地图时，应将静态占据图、定位点云、初始位姿及 RViz 固定帧对齐到同一地图坐标系。新场地需要准备配套地图和初始位姿。

## 部署

目标环境采用 Ubuntu 20.04、ROS 1 Noetic 和 R1-D 上的 `~/ros_pkg_r1d` 目录布局。安装前核对 [运行路径](../command/g1/environment.sh)、地图及定位 profile、DDS 网卡和当前档位。将本仓库的 `command/` 同步到机器人工作区的同名目录，保留脚本相对路径。将 `bridge/` 中的 ROS 包放入底盘桥 catkin 工作区，按其 [CMake 构建定义](../bridge/CMakeLists.txt) 准备 Unitree SDK 头文件和库并构建。第 6 步使用的可执行文件路径由 [6drive.sh](../command/g1/6drive.sh) 指定。

G1 规划源码和对应二进制由部署环境提供。重规划补丁以 R1-D 现用的 G1 `plan_manage` 版本为基线，在该包目录先运行 `git apply --check /path/to/r1d_guard_replan.patch`，通过后应用并重编 `scan_planner_node`。已有现场副本可能使用 CRLF，先在构建副本统一换行。现有规划库采用 OpenCV 4.2，编译与链接也应使用同版本，部署前用 `ldd -r` 检查缺失或未解析的符号。第 5 步需要加载重编的局部规划器才能响应受阻反馈。

Super-LIO 同步诊断补丁以 R1-D 当前已经应用重定位同步修复的 `ROSWrapper.cpp` 为基线。应用 `bridge/r1d-super-lio-sync-diagnostics.patch` 后重新构建定位节点。同步判定的最大 IMU 间隔为 `0.10 s`。超过该值时仍暂停里程计输出，并记录扫描区间及实际最大 IMU 间隔。

## NoMachine 六终端

在 R1-D 的 NoMachine 桌面上依次启动 1 至 5 号脚本，每步使用独立终端。

```bash
bash ~/ros_pkg_r1d/command/g1/1lidar.sh
bash ~/ros_pkg_r1d/command/g1/2loc.sh
bash ~/ros_pkg_r1d/command/g1/3output.sh
bash ~/ros_pkg_r1d/command/g1/4planner.sh
bash ~/ros_pkg_r1d/command/g1/5local.sh
```

**第 6 号普通导航。** 第 6 个终端先运行预检。看到 `G1_DRIVE_CHECK_OK` 后，运行第二行并等待 `G1_DRIVE_READY`。在 RViz 用 `2D Nav Goal` 点新目标，拖动箭头设定到达朝向。之后每个新目标都可以从 RViz 发送。

```bash
bash ~/ros_pkg_r1d/command/g1/6drive.sh --check
bash ~/ros_pkg_r1d/command/g1/6drive.sh
```

**第 6 号自动巡检。** 保持前 5 个终端运行。预检通过会打印 `G1_INSPECT_CHECK_OK`。执行第二行后会从当前已定位的位姿自动导航到第一个 `approach`，按文件顺序执行每个箱体的 **1→2→3→4→1**，完成后自动返航。

```bash
bash ~/ros_pkg_r1d/command/g1/6drive.sh --check --inspect ~/ros_pkg_r1d/command/g1/inspection-corners.json
bash ~/ros_pkg_r1d/command/g1/6drive.sh --inspect ~/ros_pkg_r1d/command/g1/inspection-corners.json
```

两个模式共用同一个底盘会话。切换时先结束正在运行的第 6 号脚本并确认底盘停稳，再在同一个终端启用另一模式。`2loc.sh` 的初始位姿用于启动定位。机器人停在实际起点后，在 RViz 核对位置和朝向。如果需要指定定位初值，第二步使用 `bash ~/ros_pkg_r1d/command/g1/2loc.sh X Y YAW_DEG`，其中 `X Y` 为 `map` 坐标，`YAW_DEG` 为角度。

仅更新底盘保护时，重启第 6 步即可。更新局部规划器时，先停第 6 步、再停第 5 步，然后按第 5、6 步顺序重启。

## 绕行与停车

- 清晰直线路段的巡航目标为 **0.25 m/s**。急弯、终点对齐或近场受阻时允许降速。
- 平移扫掠按 R1-D 矩形车身沿当前曲率检查，纯原地转向按指令方向检查短程旋转扫掠；不再用圆形包络拦截弧线侧边。车辆已在移动时，局部栅格使用底盘反馈的实际弧线，并保留原有最小前向检查距离。局部弧线检查使用栅格中心，避免 5 cm 栅格边缘把车身外的侧格误判为碰撞；静态地图、车身内真实占用格和未知格仍拦截。检查距离包含制动、控制周期和感知延迟。轮轴中心位于 `base_link` 后方 **0.037284 m**。`G1_SWEEP_DIAG` 的 `sweep_model`、`sweep_angle_rad`、`footprint_half_width_m` 记录检查几何。
- 局部规划器生成新轨迹时，执行器重新计算路径转向目标。`PATH_TURN_REPLAN` 日志事件记录旧轨迹和旧锁定朝向，随后采用新轨迹的方向；终点朝向对齐继续使用该目标的最终朝向。
- 正常请求按动态制动距离和 **0.30 m** 的最小前向扫掠距离检查。若局部占用格拦住当前轨迹的前进请求，底盘停稳且转向扫掠有净空时，可以先原地对准轨迹，日志记录 `G1_TURN_AFTER_SWEEP`。短程复核沿原曲率执行，速度上限为 **0.10 m/s**，已经低于该速度的受阻弯道也会复核。复核距离按制动模型计算，下限为 **0.12 m**，实测运动扫掠独立检查。
- 确认局部占用格持续拦截约 **0.35 s** 后，保护节点通过 `/r1d_g1/guard_replan` 通知 G1。规划器按当前目标和轨迹身份核对消息，复用原有的受阻重规划。受阻满 **3 s** 时记录超时，仍需经过扫掠检查才能恢复运动。

## 集装箱巡检

**当前版本每个箱体填写一个接近点和四个粗略角点。** G1 用接近点导航到箱体外侧。四角只提供大致轮廓，首角及相邻边朝向帮助雷达搜索箱面和确认巡检顺序，不要求角点坐标精确。靠近距离、沿边行驶距离和停车位置由现场观测决定。

1. 从初始定位点用当前 PGM 和 G1 导航驶往首个箱体的接近点。到点停稳后，将底盘控制权交给贴边控制。
2. 到场用多帧 L2 点云拟合箱侧壁和端面，确认实体 1 号角并对齐首边。箱体的实际长度、宽度和角点随现场观测更新。沿边以车身外沿距箱面约 **0.30 m** 为目标，允许小幅航向修正。按 **1→2→3→4→1** 巡检，在 2、3、4 号角停稳后转向，走完最后一面后在 1 号角外侧停车。
3. 沿箱阶段遇障时沿当前边停车等待。定位有效且连续新帧确认原路线清空后，自动从原进度续走当前边。人工停止结束本次任务。一个箱体完成后停稳，再用 G1 导航到下一个箱体的接近点。G1 在到箱和箱间转场阶段可以绕行重规划。

`inspection-corners.json` 的 `settings` 可调整目标净空、净空区间、巡检速度、首次找角范围、短时缺帧容忍时间和转向误差容忍度。`corner_advance_m` 默认 `0.18`，使 2、3、4 号角的转弯停车位沿来向延后 18 cm，可设为 `0` 恢复原转弯位。转弯角点由实时雷达侧面端点或相邻面的交线连续测量确认，再按测量出的来向和下一边计算转弯点；四个地图角点不决定实车的转弯位置。地图点继续提供接近位置、1 号角搜索起点和巡检顺序。到达后先用实时点云确认 1 号角，面向箱面并按车身外沿的实测净空靠近，再转向首边并对齐 1 号角。靠近行程由实时净空决定。沿箱根据连续点云调整距离与航向，按实测角点确定每条边的停车位置。

**不使用扫描器的多箱导航入口。** 在当前只验证导航时，用第 6 号 `6drive.sh --inspect ROUTE_JSON` 直接运行 `InspectionMission`。`containers` 中可以配置多个箱体，任务按列表顺序逐箱导航到 `approach`、实时找角并贴边走完 `1→2→3→4→1`，然后导航到下一个箱体。所有箱体完成后自动返回本次任务开始位姿，或返回顶层 `return_pose` 指定的位置。先执行 `--check --inspect`，再正式执行 `--inspect`。不要同时运行普通第 6 号导航或 `nav_scan/start.sh`。

`nav_scan/start.sh --run` 是另一个包含扫描器的联动入口。当前联动代码在每个箱体完成后都会调用扫描器 `finish`，尚未实现每箱扫描器重新启动，因此多箱任务暂用上面的纯导航入口。等扫描器生命周期支持逐箱重开并完成测试后，才能用联动入口执行多箱任务。

短时缺帧时，控制器用最近有效箱面按当前位姿计算净空。箱面或定位持续失效、底盘反馈超时、扫掠范围内有真实障碍时，当前阶段停车等待，数据恢复或障碍清除后续走。转场的局部轨迹提前结束时，6 号会等待规划器更新；持续无进展则从当前位姿重新提交同一个接近目标。已更新的工作区源码在下次部署和启动后会记录 `G1_INSPECT_HOLD`、`G1_INSPECT_RESUME`、`G1_INSPECT_APPROACH_LOCAL_END` 和 `G1_INSPECT_APPROACH_LOCAL_RETRY`。`G1_INSPECT_FACE_DIAG` 与 `G1_INSPECT_EDGE_DIAG` 记录实际净空、指令和轮速反馈。`G1_INSPECT_CORNER`、`G1_INSPECT_EDGE_DONE` 和 `G1_INSPECT_TURN` 记录实测角点、停车误差和换边。四个面都完成后进入箱体清单中的下一个接近点。定位或雷达无法恢复、底盘桥断开或收到人工停止时，任务会保持停车，需要现场处理后重新启动。任何软件都不能在定位、雷达、底盘桥持续失效或真实障碍未清除时保证继续运动。

### 在 RViz 采集点位

1. 保持第 6 号停止，启动 1 至 5 号。确认 RViz 的 `Fixed Frame` 是 `map`，机器人姿态和实时点云与当前地图对齐。
2. 在 RViz 工具栏用 `+` 添加 **Publish Point**。在 NoMachine 另开一个终端，执行下面的命令后，回到 RViz 用 **Publish Point** 单击想记录的位置。每采一个点，重新执行最后一行。首次出现 `does not appear to be published yet` 时，保持命令运行并点一次。记录 `frame_id: "map"` 对应的 `point.x`、`point.y`，单位为米。

   ```bash
   source ~/ros_pkg_r1d/command/g1/environment.sh
   rostopic echo -n 1 /clicked_point
   ```

3. 给每个箱体采五个坐标。`approach` 点在 1 号角附近的外侧通道，选能容纳车身并有空间对准箱面的可达位置。`corners` 点选四个实体角在地图上的位置，从 1 号开始按巡检方向排列，使箱体始终在车的左侧。四个角均要保留。第 4 个角仍用于校验箱体形状和顺序，后续停车目标由雷达观测确定。
4. 如需记录固定返航点，先让车在该位置停稳，在上述终端运行 `rostopic echo -n 1 /r1d_calibrated/odom`，核对 `header.frame_id` 为 `map`，保存 `pose.pose.position.x/y` 和 `orientation`。在 RViz 记下机器人箭头方向，返航时可用它设置到达朝向。若需要把姿态用于 `2loc.sh`，可用下述命令直接记录 `X Y YAW_DEG`。

   ```bash
   python3 - <<'PY'
   import math
   import rospy
   from nav_msgs.msg import Odometry
   from tf.transformations import euler_from_quaternion

   rospy.init_node('record_r1d_map_pose', anonymous=True)
   odom = rospy.wait_for_message('/r1d_calibrated/odom', Odometry, timeout=5.)
   if odom.header.frame_id != 'map':
       raise SystemExit('Expected /r1d_calibrated/odom in map frame')
   pose = odom.pose.pose
   q = pose.orientation
   yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
   print(f'{pose.position.x:.3f} {pose.position.y:.3f} {math.degrees(yaw):.2f}')
   PY
   ```

### 增加、删除和修改点位

先在 R1-D 的 NoMachine 终端备份配置，再用 `nano` 或桌面文本编辑器打开。

```bash
route="$HOME/ros_pkg_r1d/command/g1/inspection-corners.json"
cp -a "$route" "$route.bak.$(date +%Y%m%d_%H%M%S)"
nano "$route"
```

`settings` 保存控制参数，`containers` 是有顺序的巡检清单。下面是现用文件中的一个箱体。没有列出的 `settings` 项使用程序默认值。

```json
{
  "settings": {"target_gap_m": 0.30},
  "containers": [
    {
      "name": "container-1",
      "approach": [-2.78, 8.28],
      "corners": [[-2.00, 7.65], [-5.88, 3.32], [-4.25, 1.88], [-0.37, 6.21]]
    }
  ]
}
```

- **增加一个箱体。** 在 `containers` 中插入一个完整对象，填写唯一的 `name`、一个 `approach` 和四个有序 `corners`。两个对象之间用逗号。插入位置决定巡检顺序。
- **删除一个箱体。** 从 `containers` 删除它的整个对象，清理相邻逗号。巡检清单至少保留一个箱体。
- **修改已有点位。** 替换该箱体的 `approach`，或替换 `corners` 对应编号的 `[x, y]`。若要换起始角，将四个角按新起点整体循环移位，并把接近点也改到新起始角附近。只改箱体之间的先后顺序时，移动整个箱体对象。
- **普通导航点和返航点。** 普通导航使用 RViz 的 `2D Nav Goal`。巡检的固定返航点写在路线 JSON 顶层的 `return_pose` 中，与 `settings` 和 `containers` 同级。

在 `nano` 中用 `Ctrl+O`、回车保存，再用 `Ctrl+X` 退出。保存后先做 JSON 语法检查，再用第 6 号巡检的 `--check` 核对箱体配置、接近点静态栅格、定位和输入。看到 `G1_INSPECT_CHECK_OK` 后，用同一个文件启动巡检。脚本在每次启动时读取配置。

```bash
python3 -m json.tool "$route" >/dev/null
bash ~/ros_pkg_r1d/command/g1/6drive.sh --check --inspect "$route"
```

### 巡检后回到起点

巡检依次走 `1→2→3→4→1`，需要四个实体角点。最后一个箱体完成后，G1 自动规划返程，沿路正常避障，到达返航位置和朝向后停稳。

`return_pose` 省略或设为 `null` 时，使用巡检启动时停稳并通过定位检查的 `map` 位姿。固定返航点使用 `[地图 X 米, 地图 Y 米, 朝向角度]`。例如 `"return_pose": [0.0, 0.0, -18.0]`，坐标和朝向应替换成当前地图的实测值。

现场扫描联动从 `~/zs_r1d/nav_scan/config/task.json` 读取 `route_file`，由 `config.py` 的 `NAV_ROOT` 解析。2026-12-14 核对的实机使用 `~/ros_pkg_r1d/command/g1/inspection-corners.json` 和同目录下的导航代码。保持这套工作区的 1–5 号运行，再使用联动入口。

```bash
cd ~/zs_r1d/nav_scan
bash start.sh --check
bash start.sh --run
```

联动扫描在 2、3、4 号角按现有提前距离暂停，转向后恢复。日志 `G1_INSPECT_EDGE_DONE from=4 to=1` 表示最后一面已走完，`NAV_SCAN_STOWED` 表示扫描机构确认收起，随后切换到普通底盘桥返航。`G1_INSPECT_RETURN_DONE` 记录到达误差，`STOP_CONFIRMED` 确认停稳。

扫描器确认收起后，返航循环不再轮询扫描会话，避免扫描子进程结束或状态过期连带中止返航。返航阶段如果底盘桥进程意外退出，联动任务会保留当前返航目标并尝试重启底盘桥，最多重试两次。`NAV_SCAN_RETURN_BRIDGE_RESTART` 会记录退出码、最后位姿、目标和剩余距离，`NAV_SCAN_RETURN_BRIDGE_RESTORED` 表示 ROS 指令连接恢复。若桥保持运行但 ROS 指令连接连续两秒未恢复，或桥连续退出超过重试次数，任务会明确报错并停止，不会误报返航成功。规划器的无路线错误仍会重发返航目标，需结合 `G1_INSPECT_RETURN_DIAG` 与 planner 日志区分地图不可达和桥进程故障。

返航采用本次实机记录的起点或指定的固定点。静态地图提供坐标参考、规划和占用约束。局部点云近场有过滤盲区，不能用空白栅格证明没有障碍。末段按现场原地旋转日志拟合的位姿偏移 `(0.303, -0.024) m` 预测转完后的落点。必要时由 G1 规划到临时转向点，日志记录 `G1_INSPECT_RETURN_PRETURN`。此修正仅用于返航控制，不修改雷达外参、机械轮轴或全局定位输出。更换定位配置后需复测。最终停稳后按实时位姿验收，原始位置误差不超过 0.25 m，航向误差不超过 0.12 rad。

自动返航连续静止且零输出 5 秒，或 25 秒内距离和末段朝向均无有效改善，会记录 `G1_INSPECT_RETURN_TIMEOUT` 并停车重试。规划轨迹编号变化不重置计时。首次下发加任务层重试共最多 3 轮。人工接管时暂停计时；回中后进入 `WAIT_RESUME`，最多等 8 秒恢复自主规划，超时保留人工停车优先级并由任务层重发同一返航目标、刷新规划时间戳，最多 3 轮。每轮记录起点/当前位姿的静态地图足迹检查、规划状态和等待原因。三轮仍无法生成可执行路线时任务停车并明确失败。定位反馈连续异常约 8 秒或停车无法确认时也会报错。扫描结束与返航到达分开记录，以 `G1_INSPECT_RETURN_DONE` 和 `STOP_CONFIRMED` 核对整次任务。

如果省略固定 `return_pose`，返航目标就是本次启动时连续定位确认的实测位置。若该位置的静态地图车体环形足迹有占用格，仅在目标与同一实测起点相差不超过 8 cm 时允许通过返航点预检，并记录 `G1_INSPECT_RETURN_STATIC_OVERLAP`。静态地图仍用于其余全局路径检查，实时局部障碍保护不变。显式配置的固定返航点不享受此例外，仍需通过静态足迹检查。

### 摇杆接管和续走

第 6 号运行时，启动后先等待新鲜的遥控数据和底盘静止确认，然后进入 `AUTO`。实体遥控器的左摇杆上下轴 `ly` 控制前后，右摇杆左右轴 `rx` 控制转向。任一轴偏离中心超过 **0.10** 时，桥切到 `MANUAL`，向 DDS 发一次零速后停止发布自主速度，让底盘控制器接收实体遥控器。若固件未切换到实体遥控，DDS 命令到期后底盘停止。把两轴都回中到 **0.06** 内后，桥进入 `WAIT_RESUME`，继续保持 DDS 静默。

在 `WAIT_RESUME` 阶段，导航检查轮速归零和连续定位。稳定后用新的目标时间戳重新发布当前目标，等待规划器生成与当前位姿匹配的路线，再请求桥恢复自主输出。桥还要求遥控数据新鲜、两轴回中至少 **0.45 s**、轮速归零至少 **0.30 s**。人工操作期间可以在 RViz 点一个新目标，恢复时会采用最新目标。RViz 可查看控制状态：

```bash
rostopic echo /r1d_g1/teleop/state
```

状态依次为 `AUTO`、`MANUAL`、`WAIT_RESUME`、`AUTO`。如果遥控数据中断、定位或规划状态还没恢复，机器人保持等待。按 `Ctrl+C` 会结束当前第 6 号任务；重新启动普通导航后需在 RViz 重新点目标。

2026-12-09 的只读采样确认 R1-D `/rt/lowstate` 可提供 `wireless_remote` 原始遥控数据，空杆时 `ly` 与 `rx` 均位于死区内。接管与续走代码已经写入移植工作区，仍需编译部署并实车验证摇杆拨动时的固件接管。第一次现场试用前保持低档并让急停可用。该交接保存当前 G1 导航目标，松杆后等定位和规划器按当前位置就绪再续走。巡检贴边段遇到人工接管时重置局部感知，在当前边重新确认箱面后续走。定位失效时保持暂停。

## 验收与排查

首段贴边检测使用 `6drive.sh --check --edge MAP_X MAP_Y [GAP_M]` 静态预检，正式启动去掉 `--check`。将检测物置于车身左侧，目标坐标用于投影确定沿箱面的停车位置。起步用连续箱面观测核对间距和航向，允许带小幅转向低速起步。走行时参考车身外沿到箱面 **0.10–0.20 m** 的间距，短时缺测减速，连续失去有效箱面时停车。`G1_EDGE_DIAG` 记录间距、航向误差、点云时间与剩余距离。`G1_EDGE_SUCCEEDED` 表示到点并确认停车。

2026-12-08，R1-D 以 **0.30 m** 为贴边目标，从上次停车点沿静止箱体行驶 **5.22 m** 到 2 号点。车身外沿到箱面的滤波距离为 **0.21–0.26 m**，沿箱边的停车误差为 **0.027 m**。现场确认普通避障低速侧向通过静止障碍物时，也可接受约 **0.21–0.26 m** 的车身净空。普通避障模式下的实车验证待完成。

直行起步前至少核对三组持续更新的局部栅格和点云，首末栅格时间戳至少相隔 **0.60 s**。`G1_STRAIGHT_PREFLIGHT_CLEAR` 记录每次通过的时间戳，`G1_STRAIGHT_SWEEP_DIAG` 的 `phase` 标明停车判定发生在预检还是走行期间。

直行模式使用 R1-D 官方底盘模型的矩形包络，半宽 **0.264 m**，前伸 **0.260 m**，后伸 **0.335 m**。底盘前后留约 **0.03 m**，两侧各留约 **0.02 m**。航向修正的扫掠按车身方向分别计算纵向和侧向的采样余量。前方 **0.85 m** 停车带沿通过短程检查的指令曲率延伸，底盘实测速度对应的制动扫掠单独检查。若航向补偿命中局部占用格，且当前和零转向预计横偏都在 **0.04 m** 内，则重新检查零转向指令。检查通过后按周期继续直行。`G1_STRAIGHT_SWEEP_DIAG` 记录位姿、指令、反馈、命中栅格及结果 `hold_correction` 或 `stop`。加装探头的外伸量和实际贴边距离需实测。

在 `~/ros_pkg_r1d/bags/r1d-g1-drive.*/drive.log` 检查 `G1_TRACKER_DIAG` 和 `G1_SWEEP_DIAG`。跟踪诊断在状态切换、轨迹变化或发布的角速度反向时立即记录，转向及距目标 **0.50 m** 内约每 **0.20 s** 采样，其余跟踪阶段约每秒采样。记录包含目标与锁定航向误差、跟踪器请求、保护输出、实际发布指令、DDS 反馈及定位推算的角速度。扫掠诊断记录占用格、低速或转向复核和最终输出速度。`G1_REPLAN_REQUEST`、`G1_REPLAN_BLOCKED`、`G1_RESUME` 及局部规划器的 `[R1D_GUARD_REPLAN] accepted` 可按轨迹编号核对。

已有现场运行记录显示 R1-D 到达过 11.116 m 规划路线的目标，停车点距目标约 0.102 m。这发生在最新绕行修复之前。之后用 61 号轨迹日志重建的 53 个单格场景中，新参数的低速重试均避开原记录命中格，另外核对了正前方障碍和实测速度扫掠仍会拦截。真实动态绕行和 3 秒内重规划响应仍需实车验收。用纸箱记录受阻、规划器接收、新轨迹和恢复输出的时间。

IMU 覆盖检查使用 `0.10 s` 最大相邻间隔，R1-D 当前约 250 Hz 的 IMU 在短时调度抖动下仍可覆盖一帧约 81 ms 的点云。出现 `IMU coverage lost` 时，日志会记录扫描起止时间、覆盖起点、最新 IMU 时间、最大 IMU 间隔及阈值。超过 100 ms 仍停发里程计，需重启第 2 步重新定位；这与代价地图拦截分别排查。
