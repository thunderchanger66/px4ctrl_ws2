# MID-360 X500：EGO 与 PX4Ctrl 运行流程

当前工作空间只有一份飞行配置。EGO 参考速度/加速度/jerk（加速度变化率）上限为 **1.0 m/s / 0.8 m/s² / 2.0 m/s³**。降低参考加速度和 jerk 可以减小对姿态与推力的突变要求；实际速度可因反馈修正与跟踪误差短时超过 1.0 m/s。验收另行统计 PX4 实测量，控制器仍有独立保护与制动余量。

## 启动和使用

依赖 ROS 2 Jazzy、Gazebo Harmonic、MicroXRCEAgent、已构建的 `PX4-Autopilot/build/px4_sitl_default`，以及已安装的 `ws_livox`、`mid360_ws` 和 `fastlio2_pgo_ws` 工作空间。当前仿真世界来自 `factory_world_2026_9_22`，且使用该世界内的 MID-360 X500 模型。首次或改动代码后构建：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/GRA_1/px4ctrl_ws2
colcon build --symlink-install --packages-up-to controller
```

按以下顺序在独立终端启动。每个终端先执行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/GRA_1/ws_livox/install/local_setup.bash
source ~/GRA_1/mid360_ws/install/local_setup.bash
source ~/GRA_1/fastlio2_pgo_ws/install/local_setup.bash
source ~/GRA_1/px4ctrl_ws2/install/local_setup.bash
```

1. 启动场景和 PX4：`ros2 launch "$HOME/GRA_1/mid360_ws/src/mid360_gazebo_harmonic/launch/mid360_posix_sitl.launch.py"`。直接用原始 launch 文件即可，无需复制到 PX4。可加 `gui:=false use_nvidia_gpu:=false` 只跑仿真服务器。
2. 启动定位：`ros2 launch fastlio2 lio_launch.py rviz:=false`。要看回环时，用 `ros2 launch pgo pgo_launch.py` **替代**这一步；PGO launch 已包含 FAST-LIO2。不要同时启动两个 FAST-LIO2 实例。
3. `ros2 launch controller bringup.launch.py start_rviz:=true`。它启动 XRCE、里程计桥、规划器、轨迹服务器、适配器、控制器及自动起飞。桥不用再手动启动。等待 `EGO may now plan and execute`。
4. `ros2 run controller manual_goal 4.0 -4.0 0.5 --auto-yaw`。坐标为 EGO 的 `lidar` 帧，z 向上；`--auto-yaw` 使用轨迹切向。也可使用第四个数值指定固定 PX4 NED 航向（单位度），不要和 `--auto-yaw` 同用。
5. 完成一次隔离试验后停止控制、定位、Gazebo/PX4，再起下一次。新 SITL 实例使用新时间原点和地图缓存。

## 定位、规划与控制

| 环节 | 数据、时间与作用 |
| --- | --- |
| Gazebo / MID-360 | 桥接仿真 `/clock`；激光点云、IMU 送 FAST-LIO2。EGO、轨迹服务器、桥、适配器、控制器和起飞程序使用 ROS 仿真时间；启动超时另用墙钟，仿真暂停不会被算作已稳定悬停。 |
| FAST-LIO2 | `/fastlio2/lio_odom` 提供 `lidar` 局部位姿和速度，`/fastlio2/world_cloud` 给 EGO 建图。PGO 的 `map→lidar` TF 和 `/pgo/path_optimized` 用于全局回环与查看，不进入本地控制。全局回环跳变不会直接改写局部设定值。 |
| PX4 里程计桥 | 将 FAST-LIO 转成 `/fmu/in/vehicle_visual_odometry`，按 PX4 本地位置消息估计 ROS↔PX4 时钟映射，保留传感器采样时序。PX4 EKF2 按当前 SITL 启动配置融合外部水平/垂直位置及速度（默认 `EKF2_EV_CTRL=7`），不融合外部 yaw；控制反馈使用 `/fmu/out/vehicle_local_position_v1`。 |
| 稳定起飞与交接 | 起飞程序先检查 PX4 本地估计有效和 EV 融合，再发起飞目标。控制器预送 Offboard 心跳，起飞到 0.50 m；速度、位置和控制状态持续满足条件后，起飞程序先停止发送设定值，再向 EGO 发带 ACK 的 `/px4ctrl/takeoff_ready`。EGO 同时要求定位与点云新鲜。 |
| EGO/FSM | 用 FAST-LIO 状态、目标点与局部膨胀栅格规划。无遮挡、低速且整段通过地图和动力学验证时，生成共线限 jerk 样条。其余工况的典型流程：生成全局参考 → 在 7.5 m 视距选局部目标 → 以三次 B 样条参数化 → 由 A* 绕开发生碰撞的片段，给 rebound 优化提供避障约束 → 优化平滑/贴合/避障/动力学 → 必要时重分配时间并重新拟合 → 检查动力学和膨胀栅格扫掠。静态越界、过低、占用目标或失效输入不会直接形成控制请求。 |
| 重规划与切换 | 正常在线切换使用固定 0.20 s 提前量。预测状态供规划和偏差检查；按旧轨迹在计划切换时刻的位置、速度、加速度建立新样条边界（C²）。`OFFER → READY → COMMIT → DUE → ACTIVATE → ACTIVE`；激活前旧轨迹继续执行并校验剩余安全窗口，并在切换时复查最新有效地图、时序和状态偏差。候选被拒不会作为普通切换生效。若旧轨迹已发现碰撞而定时切换不可用，安全分支仍可从实测状态生成通过碰撞及动力学复查的即时替代轨迹；无法安全替换时制动或上报故障。 |
| `traj_server` | 按 ROS 时间采样激活样条，向 `/drone_0_planning/pos_cmd` 发同一时刻的 P/V/A 与航向；结束后保持参考端点，速度与加速度归零。`/drone_0_planning/active_path` 与 RViz 红线来自同一条激活样条。 |
| 参考适配器 | 用 `R(x,y,z)=(y,x,-z)` 转成 PX4 local NED；位置另外加用两路带时序的定位估计对齐的原点平移，速度和加速度只旋转。航向为 `π/2−yaw_lidar`，再由控制器处理 PX4 heading reset。对过期、异常帧和不连续参考做检查；输出 `/controller/desired_state`。 |
| PX4Ctrl | 以 NED 位置、速度跟踪同帧期望，使用现有 filtered-trend PD-MRAC 外环及有界加速度前馈补偿，转换为姿态四元数和归一化推力；发送 PX4 Offboard 心跳、姿态/推力设定值和必要的车辆命令。PX4 执行姿态、角速度内环和执行器分配。 |
| 终点与异常 | EGO 用新鲜 FAST-LIO 评估终点，误差 ≤0.05 m、速度 ≤0.20 m/s 持续 0.4 s 才记录 `settled`。低速近终点残差可走受地图、导数和时间预算约束的短纠偏，最多尝试 3 次。遇障碍先尝试重规划；旧轨迹不再可安全跟随时，采用同一动力学与碰撞检查生成制动样条。没有安全制动、关键定位失效等交给已有控制器保护；仿真失效用例验证故障被锁存；重启时应重新跑完整启动与估计器对齐流程。 |

三次 B 样条的速度、加速度和 jerk 依次由差分控制点和相应 knot 跨度生成。若某阶次数为 `p`，该阶的导数控制点为 `p(P[i+1]−P[i])/(u[i+p+1]−u[i+1])`；逐阶去除首末 knot 后继续求导。验证使用控制点的凸包性质，而非靠少量轨迹采样来近似峰值。给定 z 向上的规划加速度 `a`，所需比力为 `f=a+g e_z`，校验比力大小、最低向上分量、倾角锥和软件导数限制。按比例 `s` 拉伸整段时间，速度、加速度、jerk 分别缩放为 `1/s`、`1/s²`、`1/s³`；重新拟合固定边界后，须再次执行全部校验。相同的重力与推力标定由 bringup 从控制器配置传给 EGO。

## 改速度应改哪里

| 层级或参数 | 当前值与目的 |
| --- | --- |
| `src/controller/config/ego_mid360.yaml`：`manager/max_vel`、`manager/max_acc`、`manager/max_jerk` | `1.0 / 0.8 / 2.0`，限制三维参考速度、加速度、jerk；`feasibility/v_up_max` 和 `v_down_max` 均 1.0 m/s。规划倾角 ≤25°，预留比力 0.5 m/s²。 |
| `src/controller/launch/bringup.launch.py`：适配器保护 | 参考加速度 `1.8 m/s²`，参考 jerk `5.0 m/s³`。保留二级保护余量；有效的 EGO 样条通常不会触发。启动校验规划限值与保护之间的关系。 |
| `src/controller/config/px4ctrl_gra_mid360.yaml`：控制和保护 | 实测速度超过 `2.8 m/s` 触发速度制动限制；合加速度限 `6.0 m/s²`；水平命令 jerk 跟踪 `6.0`、悬停 `4.0 m/s³`；倾角 `30°`；推力 `0.08–0.95`（悬停标定 `0.864`）；航向速率/加速度 `0.60 rad/s` / `0.80 rad/s²`。这些数值涉及闭环反馈与应急制动，和 EGO 参考设定分开。 |

日常调跟踪速度只改 EGO YAML，重启 bringup；参数写入源码配置后用上面的编译命令同步安装目录。已有测试标准针对 `1.0/0.8/2.0`；若日后调参，先明确更新验收基线，再重新验证终点、跟踪和异常处理。

## RViz 与排查

原有白底、Orbit 视角、`lidar` 固定帧及显示分组保留。红线是当前执行的样条，蓝线是 FAST-LIO 已飞路线，`map inflate` 是规划采用的膨胀栅格。候选不会覆盖红线；晚打开的 RViz 也会收到当前红线。原配置里的旧仿真全局地图和 robot 标记是为兼容布局保留的显示项，当前 bringup 无发布源时可能为空。

- 一直未启动：检查 `/clock` 是否推进、`/fastlio2/lio_odom` 和 `/fmu/out/vehicle_local_position_v1` 是否正常、PX4 是否融合 EV，并查看 `/px4ctrl/status` 与 `takeoff` 日志；未交接前不要反复发送同一目标。
- 起飞后没有红线：检查 `EGO_PLAN_EVENT`、地图是否持续更新、目标是否在可飞高度/可用地图内，及 `/drone_0_planning/switch_status`。地图更新需要有效 odom 和 cloud 两者。
- 临近终点而状态未报告成功：分别看 `EGO_TERMINAL` 和 PX4 NED 的误差；二者使用的估计器、距离阈值和驻留时间不同。只有日志 `result=settled` 才是 EGO 的严格到达确认。
- 自动测试：在工作空间运行 `bash scripts/run_ego_engineering_suite.sh /tmp/ego-engineering-2026-12-01`。脚本逐组独立启动并清理自己的进程，输出 `acceptance.json` 和原始 rosbag；请用新输出目录防止误覆盖。测试门槛、结果和范围见 [本轮验收报告](../test/experiments/2026-12-01_ego_engineering/RESULTS.md)。

直线几何、实测频率、时间契约及巡检接线见 [直线链路重构](straight_chain_refactor.md)。
