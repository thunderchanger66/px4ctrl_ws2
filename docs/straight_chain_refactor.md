# 直线跟踪：几何、反馈与时钟

适用于当前 `px4ctrl_ws2` 及 `ego_planner_navigation` 共用的 MID-360 X500 SITL 导航栈。基本启动流程和安全限值见 [EGO 运行流程](ego_engineering_workflow.md)。本次保留 1.0 m/s、0.8 m/s²、2.0 m/s³ 规划上限、姿态/推力保护和 PD-MRAC 自适应律。

## 为什么横向摆动

用首个 EGO 位置和目标在 XY 平面的连线作为统一基准。要分别看四个量：EGO 参考到连线的横向误差、适配器同时间戳的坐标转换残差、实测估计到连线的横向误差、以及 PX4Ctrl 自己看到的跟踪误差。旧版两组同目标 `(10,0,0.5)` 的录包表明：

- 优化器会保留起始实际横向速度、从全局曲线选局部目标，并在视距更新或终点纠偏时重新拟合。无障碍不意味着几何共线；两组旧录包的参考最大横偏分别是 2.48 cm 和 12.65 cm。不能用闭环增益去消除参考本身的弯曲。
- 同时间戳的 `/controller/desired_state` 与旋转换算后的参考吻合，日志平移值自身只打印到 0.1 mm。这两组不支持“适配器把直线旋弯”的假设。
- 就算规划参考已共线，定位噪声、起步状态、姿态响应和有一拍滞后的反馈仍可造成横偏。FAST-LIO 和 PX4 NED 是有关联的两种估计（EKF2 融合 FAST-LIO），不能当作独立真值。实验另外记录 Gazebo 基座真值，并用其自身的飞行端点连线评估物理横偏；与规划帧的绝对偏置不在同一统计口径。

## 底层改动

1. **几何和速度分开。** 新目标处于待规划状态、初始速度不超过 0.04 m/s 时，如果在同一张新鲜膨胀图、同一局部窗口内，整条线段都安全，直接构造 `p(t)=p0+s(t)(p1−p0)`。标量 `s` 采用七段限 jerk 速度曲线，在均匀 knot 上一次积分生成三次 B 样条；速度和加速度连续，起止均为零。加减速相位在 knot 边界，控制点不需要再通过近似拟合偏离中心线。速度上限的 98%、加速度上限的 45% 和 jerk 上限的 27.5% 用于生成初始候选；继续用全套导数/推力/倾角/碰撞验证，可做纯时间拉伸。超过认证窗口、飞行中切换、存在障碍或验证失败时，走原 EGO 的 rebound/A*、C² 换轨或安全制动。不能为了保直线拉平避障轨迹。
2. **横向闭环独立补偿。** 在最终姿态/推力投影前，以 NED 水平参考速度的单位法向 `n` 提取横向位置与速度误差，对近直线补偿 `sat(0.40 e⊥ + 0.55 v⊥, ±0.25) n`（m/s²）。随速度及参考法向加速度平滑退出，交接、超速和饱和时不加；不修改 MRAC 律，不改沿线控制或安全限幅。
3. **统一时间边界。** 控制周期内使用同一个 `now` 做 yaw、dt 和参考对齐；只对时间戳之后 20 ms 内的连续样本做二阶 P/V 补齐，交接时禁用，旧指令不被负年龄当作新指令。里程计桥只在收到 PX4 local position 时建立 `t_px4≈r*t_ros+b` 的观测配对，不再拿最新激光回调的 ROS 时刻配过去的 PX4 包。`timestamp_sample` 始终从 FAST-LIO 样本时间换算；保留有界时钟回基、非单调拒绝和状态过期检查。
4. **巡检接口归一。** `ego_planner_navigation` 提供共用导航包；全局路由仍从 `/goal_pose` 收任务，对齐 `world↔lidar` 后向 `/inspection/ego_goal` 发航点；公共 bringup 只改目标 remap。FAST-LIO 实测云直接进 EGO，长期静态图只走 `/inspection/ego_static_cloud`，不会覆盖实时样本时序或掩盖掉线。EGO 膨胀图使用对应实时扫描时间作为数据戳；静态图仍参与碰撞。巡检启动先等定位、对齐、地图和 DDS，之后发起飞与规划交接。控制输入仍来自同一个适配器，没有新增飞行指令发布者。

## 数据频率与时间语义

| 边界 | Topic / 时钟 | 频率和用途 |
| --- | --- | --- |
| Gazebo → ROS 全栈 | 单一 `/clock`，仿真时间 | Gazebo 世界源；暂停会停仿真定时器。超时等待进程用单调墙钟；不能拿来推进轨迹。 |
| MID-360 → FAST-LIO | `/livox/lidar`、`/livox/imu` | 点云按扫描产生；FAST-LIO 以 20 ms 墙钟定时检查输入，不等于 50 Hz 发布里程计。当前 SDF 配置为 LiDAR 10 Hz、IMU 200 Hz；FAST-LIO 输出约 10 Hz，戳为扫描末时刻。 |
| FAST-LIO → EGO / 桥 | `/fastlio2/lio_odom`、`/fastlio2/world_cloud`，`lidar` | 同一估计链路。地图需有效 odom 和实时扫描；规划窗口保留近期点，不用处理时间刷新采样年龄。 |
| FAST-LIO → PX4 EKF2 | `/fmu/in/vehicle_visual_odometry`，NED/FRD，PX4 DDS 时间 μs | 事件驱动约 10 Hz；`timestamp` 表示桥取得的当前 PX4 时钟基准，`timestamp_sample` 是采样时刻。PX4 内部融合延迟不同于 ROS 包到达间隔。 |
| EGO 内部 | FSM / 安全监测，ROS 仿真时间 | FSM 100 Hz，碰撞检查 20 Hz；实际求解按事件触发。RViz 膨胀图最多约 9.1 Hz。 |
| 轨迹服务器 → 适配器 | `/drone_0_planning/pos_cmd` → `/controller/desired_state` | 实测均约 100 Hz。P/V/A 同一个采样时刻；适配器沿用原戳，`(x,y,z)→(y,x,-z)`，位置再加常量平移，yaw 转 NED。 |
| PX4 EKF2 → PX4Ctrl | `/fmu/out/vehicle_local_position_v1` | 本工作区 SITL 实测约 50 Hz；100 Hz 控制循环通常跨两个 tick 使用同一反馈。当前反馈以最近一帧为准。 |
| PX4Ctrl → PX4 内环 | `/fmu/in/offboard_control_mode`、`/fmu/in/vehicle_attitude_setpoint_v1` | 100 Hz 控制循环，PX4 自己执行姿态/速率环与电机分配，不以 ROS 频率代称内环频率。 |
| 巡检路由 | `/goal_pose`、`/inspection/ego_goal`、`/inspection/ego_static_cloud` | 路由 5 Hz 调度，航点为事件，静态局部快照 1 Hz。只读的 Gazebo world 对齐不直接作为 PX4 控制反馈。 |

频率和到达年龄由 `scripts/analyze_straight_chain.py` 从 MCAP、`/clock` 和消息头测出。录包观测年龄不是飞行器机械响应时间，也不是 PX4 EKF 的全部有效延迟。ROS Time 和 Offboard 语义可参照 [ROS 2 Clock and Time](https://design.ros2.org/articles/clock_and_time.html) 与 [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard.html)。

现场诊断顺序：首先看 `EGO_STRAIGHT`、`EGO_PLAN_EVENT` 是否选到预期分支；其次比较同戳 P/V/A 和控制器 debug 的 `position_error/velocity_error`；最后用 Gazebo 真值或独立外测区分估计误差和机体运动。不要通过改变坐标旋转或降低避障极限去消除横偏。

## 后续同步

以 `px4ctrl_ws2/src` 的控制器、规划器、转换桥和消息包为共用基线。共用控制、规划、消息和里程计桥以 `px4ctrl_ws2/src` 为当前维护基线，本轮更新已复制到 `ego_planner_navigation/src`。巡检特有的任务、相机和场景仍保留在 `inspection_ws`；启动时从 `ego_planner_navigation/install/setup.bash` 加载导航包并运行该工作空间的全局路由节点。两个工作空间分别构建，单次运行只加载一个导航 overlay。

报告及可复跑命令见 [直线与巡检验收](../test/experiments/2026-12-01_straight_refactor/RESULTS.md)。
