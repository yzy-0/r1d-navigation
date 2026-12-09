# R1-D 导航移植

把 G1 的 ROS 1 全局和局部规划接到宇树 R1-D。使用 L2 点云与 Super-LIO 定位，R1-D 专用路径跟踪器根据实时位姿计算线速度和转向，底盘桥按 R1-D DDS 协议输出。

- [移植、部署与验收说明](docs/porting.md)
- [六终端入口、跟踪器和扫掠保护](command/g1/)
- [ROS 到 R1-D DDS 桥及点云适配](bridge/)
- [G1 局部规划器受阻重规划补丁](command/g1/r1d_guard_replan.patch)
- [Super-LIO IMU 覆盖诊断补丁](bridge/r1d-super-lio-sync-diagnostics.patch)

这里维护 R1-D 适配层。G1 规划工作区、Unitree SDK、Super-LIO、L2 驱动及环境地图需要在部署端准备。场地地图、录包和设备凭据按现场单独管理。
