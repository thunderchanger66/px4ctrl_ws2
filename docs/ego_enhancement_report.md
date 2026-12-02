# EGO 规划、轨迹服务器与 PX4Ctrl 链路改进报告

> 历史阶段记录。本文中的多配置启动命令已由 [当前单配置流程](../README.md) 取代。

日期：2026-11-30  
工作区：`/home/thunder/ego_planner_navigation`；同步目标：`/home/thunder/GRA_1/px4ctrl_ws2`  
主工作区基线提交：`cdd52a540ab26a4e02ef0ff0e55b2f151f6b705c`（`main`，开始时工作树干净）；目标工作区基线提交：`72165f96a94efc37ef56b78c82e6382dcd23dfcf`（`main`，除用户提供的规范文件外干净）。目标仓库 EGO/launch 原始源码与主工作区有差异，已保留其独有实现并逐项适配。  
开发规范：`/home/thunder/GRA_1/px4ctrl_ws2/EGO_Codex_Development_Spec.md`（已完整阅读）

## 结论与范围

本轮保留旧行为作为默认对照：动力学 profile 默认为 `legacy_norm`，延迟预测默认为关闭。新增 P1 四旋翼平动可行域、候选统一验证和有界重定时；新增 P2 恒速度/可选恒加速度状态传播及 planner/server 两阶段定时切换协议。P3–P6 先审核了当前实现：保留已有的边界条件拟合、整轨迹碰撞采样、点云体素时效和有限终点纠偏，并仅为 P6 增加到点稳定时间。没有修改 PX4Ctrl 的 PD-MRAC 控制律、姿态/推力保护、frame 与 topic 的现有对外语义。

验证覆盖 C++ 编译、离线约束/预测单测、traj_server 的真实 ROS 消息握手，以及工厂世界 PX4 SITL 的 profile/规划冒烟。SITL 冒烟确认两种 P1 profile 都能收到目标并让 EGO 和 traj_server 接受轨迹；它不等于完成五点任务或统计任务成功率。P2 消息协议在独立 ROS 测试中完成 OFFER→READY→COMMIT→DUE→ACTIVATE→ACTIVE。完整 SITL 场景没有触发一次需要预测重规划的动态障碍事件，因此尚无 P2 的飞行切换误差数据，也不能据此声称预测重规划改善了跟踪。

## 已审查的真实数据链

FAST-LIO `lidar` 局部连续坐标（Z-up）提供 `/fastlio2/lio_odom` 和点云；EGO 输出三次 B-spline；`traj_server` 以 ROS 时间采样并生成 PositionCommand；adapter 把局部规划参考一次转换为 PX4 local NED；PX4Ctrl 消费适配后的参考并通过现有 PD-MRAC 控制链路下发姿态/推力。FAST-LIO 到 PX4 EKF2 的 EV odometry bridge 是另一条融合链路，不将 PGO 的全局回环校正直接送进局部规划闭环。

P0 已补充 map generation/点云帧年龄、EGO 每次规划的输入状态、目标、profile、约束和规划分段/总耗时、导数控制点峰值，以及轨迹服务器接受日志和统一 rosbag 录制脚本。steady-clock 规划耗时只用于测量计算时间；所有轨迹开始/切换时刻仍使用 ROS clock。

## P0：基线和可观察性 — 完成

- 在规划日志中加入 `EGO_PLAN_EVENT`，包括 `plan_id`、新旧 `traj_id`、frame、起点 p/v/a、局部目标、限值、地图 generation/年龄、规划结果与失败原因。
- 记录 B-spline 速度、加速度、jerk 导数控制点峰值和 steady-clock 规划耗时；server 记录接收时间、计划开始时刻、时长及控制点数。
- `GridMap` 提供 map generation、最近云帧年龄和 frame ID。
- 新增 `scripts/record_ego_diagnostics.sh`，可录制 ROS clock、目标、里程计、点云、轨迹、adapter/controller debug 与 PX4 local-position 等话题。

## P1：四旋翼平动动力学可行域 — 实现并离线/SITL 冒烟通过

新增共享纯计算模块 `quadrotor_feasibility.h`。定义规划坐标为 Z-up、ENU 式重力补偿：

\[
 f=a+g e_3, \qquad T_{norm}=\|f\|/(g/T_{hover,norm})
\]

其中 PX4 的归一化 hover thrust 用作推力比例近似。施加水平速度、爬升/下降速度、可选总速度约束；加速度满足软件限制、推力上限及 reserve、倾角上限、垂向力下限，jerk 满足规划限制。规划上界为

\[
\|f\|\le g\,T_{max}/T_{hover}-a_{reserve},\quad
\|a_{xy}\|\le f_z\tan\theta_{max},\quad f_z\ge f_{z,min}.
\]

这些量描述平动参考的保守可行域，不包含电机转速、力矩带宽、风扰等完整飞行器可达性证明。

代价使用统一不等式 `g(x) <= 0` 的平方铰链：

\[
J_c=w_c\left(\max(0,g_c(x))/s_c\right)^2,
\quad \nabla_xJ_c=2w_c\max(0,g_c)\nabla g_c/s_c^2.
\]

速度、加速度和 jerk 都以 B-spline 导数控制点按实际 knot 差分计算；单个 knot span 内由其导数控制点凸包保证连续曲线的导数不越界。梯度沿差分系数反传到位置控制点。Legacy 模式沿用原速度/加速度/jerk norm 代价和兼容容差，并有逐项回归覆盖。

不通过仅增大惩罚权重来“修正”轨迹。先对原几何 B-spline 做纯时间膨胀，利用速度按 `1/alpha`、加速度按 `1/alpha^2`、jerk 按 `1/alpha^3` 缩放估计初始比例；推力、倾角和垂向力约束使用相应的重力补偿模型估计。随后在固定初末 p/v/a 条件下重拟合、优化，并重新做动力学与膨胀地图检查。重拟合不通过时有界增大时长后重复验证；超过 `max_time_scale` 或尝试上限即拒绝候选，不发布软惩罚但物理校验失败的轨迹。

Profile 参数位于 `src/ego/ego_planner/config/`：默认 `legacy_norm.yaml`；`quadrotor_sitl.yaml` opt-in。当前 SITL 近似值：`hover_thrust=0.864`、`min_thrust=0.08`、`max_thrust=0.95`、reserve `0.5 m/s²`、倾角 `25°`、垂向力下限 `1.0 m/s²`。这不是实机标定结果，不能据此宣称真实机体动力学极限。

## P2：规划延迟预测与定时切换 — 实现；单测/协议通过；完整 SITL 切换待验证

状态快照包含 odometry 采样时间、p/v/a、map generation、goal generation 和 active traj ID。预测公式为

\[
\hat p(t_s)=p_m+v_m\tau+\tfrac12\hat a_m\tau^2,\quad
\hat v(t_s)=v_m+\hat a_m\tau,\quad \tau=t_s-t_m.
\]

`cv` 模式令传播加速度为零；`ca` 模式仅在速度差分经过有效 dt、限幅、异常值拒绝和一阶低通滤波后启用。坏时间戳、过陈旧状态、过长预测、非有限输入均拒绝预测。没有把未经旋转/去重力的 IMU 值当作运动加速度，也没有使用 PX4 控制器请求加速度当作真实加速度。

切换协议新增 `TrajectorySwitch` 和 `TrajectorySwitchStatus`：planner 发 OFFER，server 检查 spline 并回 READY；planner 在旧轨迹覆盖切换窗口、候选轨迹当前地图碰撞检查、状态新鲜度和目标代次复核后 COMMIT；server 在预定 ROS 时间到达时仅发 DUE，继续保持旧轨迹；planner 再次检查状态、地图 freshness、目标、候选局部碰撞和切换延迟后发 ACTIVATE；只有 server 确认 ACTIVE 后 planner 才更新 active 数据。超时/拒绝时保留旧轨迹并重试；切换时状态、时钟或安全复核失败则进入已有受控 hold/emergency 路径。协议默认关闭。

P2 的 plan start、plan finish、scheduled switch 和 odometry stamp 使用 ROS 时间语义；steady clock 只记录计算耗时。规划耗时门限比较使用 ROS elapsed，避免将 wall-clock 秒错误加进暂停/非实时仿真时间。

## P3：导数一致交接 — 审计并保留现有实现

当前 `parameterizeToBspline()` 已通过固定首尾 p/v/a 控制点保持边界，P1 重拟合继续使用相同边界。`UniformBspline` 依据实际 knot 派生速度、加速度、jerk 控制点，未将 controller 中独立 p/v/a blend 宣称为严格 C2 轨迹。现有单元测试包含初末边界和时间伸缩检查。本轮没有额外叠加一个会改变 EGO 边界条件的五次 bridge。

## P4：碰撞及失败回退 — 审计并保留原安全路径

发布前候选轨迹做完整 duration 采样碰撞检查，并显式包含端点；采样间隔不大于 0.05 s，且按速度上界控制到四分之一体素以下。在线 collision timer 检查活动轨迹和膨胀地图；碰撞时先规划替代轨迹，替代失败则发布受控 hold，不继续执行已知碰撞路径。未知/地图外点不作为可行路径。该离散检查不是严格 swept-volume 证明，极窄障碍仍需更强体素穿越验证；地图 freshness 目前记录且 P2 使用，但尚未把所有云停更情形升级为独立系统级故障状态。

## P5：地图时效/体素/机体余量 — 审计，保留已有能力

点云命中体素已有基于 ROS 时间的 `cloud_voxel_retention_sec` 清理，launch 当前值为 4 s；P0 增加 cloud age 和 map generation 观测。当前 FAST-LIO `world_cloud` 是供 EGO 使用的点云输入，不具备足够射线/可见性证据，故没有把未命中点推断成自由空间或清除历史障碍。地图膨胀和 A* 步长本轮未改变，以免未经窄通道/机体几何标定降低已有避障保护。

## P6：终点纠偏、调度和适配器 — 审计，增加稳定到点条件

保留已有短距离五次多项式纠偏、动态/膨胀图检查、最多 8 次时长尝试，以及 FSM 最多 3 次终点恢复；未达容差不会标成成功。此前仅在终点一次采样满足位置/速度阈值即可判完成，本轮增加独立开关 `fsm/goal_stability_enabled`（默认 `false`）；开关启用后，`fsm/goal_stable_duration_sec` 默认 0.40 s，要求参考误差、实测位置误差和速度同时持续满足后才完成。关闭时保持旧版单时刻到点判据。速度容差默认 0.20 m/s。显式启用 dwell 的单次 SITL B5 smoke 到达 `(4,-4,0.5)`，最终NED目标误差0.00575 m。已有碰撞触发优先级保留，普通目标调度未以节流替代碰撞事件。adapter 继续分别记录原始规划加速度与下发加速度；加速度 preview/限幅属于控制前馈变换，不视作规划 spline 原始导数。

## P7：验证/消融状态

本轮已执行：

1. 完整工作区 9 个 ROS 包以源码重建通过。
2. `bspline_opt` 10 项物理约束/解析梯度等测试通过；另 2 项轨迹/多项式测试通过。
3. EGO prediction 单测 4 项通过：恒速度、恒加速度、陈旧/未来/非有限状态拒绝、滤波加速度估计。
4. controller integration 2 项通过。
5. ROS 独立轨迹服务器协议测试通过：`OFFER → READY → COMMIT → DUE → ACTIVATE → ACTIVE`；server 在 COMMIT 后继续输出旧轨迹，收到 ACTIVATE 才切换。
6. P1 相同目标 `(4,-4,0.5)` 完成 B0 Legacy 与 B1 Quadrotor 各 10 次独立重启；每次独立启动和关闭 PX4/Gazebo/FAST-LIO/Agent/controller，并录制 PX4-NED rosbag。10 次全进入成功率分母，目标误差≤0.2 m 的任务分别是 Legacy 8/10、Quadrotor 7/10。成功集 RMSE 均值分别 0.0834±0.0098 m 与 0.0804±0.0061 m，P95 均值 0.1675±0.0230 m 与 0.1552±0.0091 m；见逐次数据 `test/experiments/2026-11-30_ego_codex/repeated_default/`；该批运行时 `goal_stability_enabled=false`。

原始 SITL 日志目录：`/tmp/ego_sitl_profile_check/{legacy_norm,quadrotor_sitl}`；P2 开关 SITL 日志：`/tmp/ego_p2_sitl_verified/quadrotor_sitl`；独立协议 server 日志：`/tmp/ego_switch_server.log`。测试结果未用人工生成数据。

P2 SITL 动态障碍重复10次，3次完成候选handover、2次安全停止、5次未发出候选：碰撞 timer 发现 2.690 s 远期占据后调度候选，规划 steady 计算 1.473 ms、ROS 计算间隔 0.057 s；server READY、planner COMMIT、到时 DUE/ACTIVATE、server ACTIVE 均有日志。切换误差 `ep=0.040327 m`、`ev=0.285126 m/s`，低于设定阈值。实际实验发现 safety timer 会在 pending 期间再次触发并取消候选，已修正为在 pending 期间监视活动轨迹切换窗口；当碰撞接近切换提前量时取消候选并转回即时安全路径。三次 handover 均记录误差；重复中仍有5次未形成 offer、2次未激活并安全停止。实验目录保留 candidate 动力学失败、膨胀目标拒绝、注入器类型错误与 EV/odom 启动超时等负样本。详细数值及失败清单见 `test/experiments/2026-11-30_ego_codex/RESULTS.md`。

尚未完成开发规范中的完整 B0–B5 同场景消融、多场景重复（水平/对角/爬升下降/急转/门洞/横梁等）、规划计算/飞行链路的0/20/50/100/200 ms延迟注入、地图断流/定位重置、障碍物真值最小距离及 B4/B5 独立开关。另做 B3 动态障碍 10 次，只有 3 次 P2 ACTIVE，2 次安全停止；B2 目标更新触发10次未形成 P2 OFFER。当前 P1/P2 统计是有失败样本的真实阶段数据，不等同于完整 P7，也不构成统计显著性/性能保证。详细逐阶段清单见 `test/experiments/2026-11-30_ego_codex/RESULTS.md`。真机未启动、未部署。

## 构建、测试和复现

```bash
source /opt/ros/jazzy/setup.bash
cd /home/thunder/ego_planner_navigation
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential --packages-up-to ego_planner controller
colcon test --executor sequential --packages-select bspline_opt traj_utils ego_planner controller --event-handlers console_direct+

# 独立 ROS 轨迹服务器协议测试（SITL-free，需要先启动 traj_server，启用 switch_protocol）
python3 scripts/test_traj_switch_protocol.py

# 在配置好的 PX4/Gazebo/FAST-LIO 主机做 profile smoke；日志目录可指定
scripts/run_ego_sitl_smoke.sh /tmp/ego_enhancement_sitl_run

# 只运行四旋翼 profile 并启用 P2 开关（需环境有障碍/重规划触发才能观察 P2 切换）
EGO_PREDICTION_ENABLED=true scripts/run_ego_sitl_smoke.sh /tmp/ego_p2_sitl_run
```

## px4ctrl_ws2 同步状态

主工作区验证通过后，按功能文件同步到独立的 `/home/thunder/GRA_1/px4ctrl_ws2`。该工作区保留自己的 PX4Ctrl 代码、bringup 默认参数和 MID-360 frame/yaw 设置；适配的文件包括 bspline optimizer/UniformBspline、planner manager/FSM/traj_server、trajectory switch 消息、launch/config、测试与报告。没有把主工作区其他 controller/PX4 配置复制覆盖。目标工作区在同步后再次单独执行 `colcon build --packages-up-to controller --symlink-install`（9 包通过）与 4 个包目标测试（18 项通过），并实测 P1 两个 profile 启动/规划接受。

## 最终状态和限制

| 阶段 | 状态 | 证据/限制 |
|---|---|---|
| P0 | 完成 | frame/time 链审计、事件日志、地图代次/云年龄、rosbag 脚本 |
| P1 | 完成实现与 B0/B1 单点重复 | 默认 Legacy 保留；解析梯度、统一终检、有界重定时；B0/B1各10次，NED连续误差只汇总成功任务 |
| P2 | 实现及部分闭环 SITL 通过，可靠性不达停止阈值 | 动态障碍10次有3次 ACTIVE，handover率30%；切换误差合阈值但两次安全停止；B2更新触发10次无 OFFER，需修正触发调度 |
| P3 | 审计通过 | p/v/a 固定边界和导数一致性已有实现与回归测试 |
| P4 | 原安全路径保留 | 离散采样检查与受控 hold；非严格 swept-volume 证明 |
| P5 | 审计通过，本轮未改地图语义 | 保留 4 s hit retention；无射线证据时不清除未命中占据 |
| P6 | 完成增量改进 | 可选稳定到点 dwell；默认关闭、开启后0.40 s；单次B5 smoke误差0.00575 m；原终点纠偏及次数上限保留 |
| P7 | 部分完成，完整矩阵未完成 | B0/B1单点各10次、B2/B3各10次、4个方向/高度单次smoke、PX4-NED bag统计和trajectory-server 0–200ms握手延迟矩阵已做；多场景重复、飞行链路延迟、地图/定位故障和B4/B5独立消融尚待做 |

构建成功不等于安全认证。`quadrotor_sitl.yaml` 推力是仿真近似；P2 切换阈值与 lead 仍需用正式延迟分布和闭环数据调定。SITL smoke 验证系统可启动、规划和接受轨迹，不代表已证明避障鲁棒性、最优 RMSE 或真实飞行性能。所有改动均留在当前工作树，未提交或推送。
