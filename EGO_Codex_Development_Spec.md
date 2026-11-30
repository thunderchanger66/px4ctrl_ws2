# EGO-Planner 后续改进开发规范（Codex 执行任务）

> 项目：`thunderchanger66/px4ctrl_ws2`（ROS 2 Jazzy）
> 基线：用户本地当前 EGO + FAST-LIO2 + PD-MRAC + PX4 工程，而非重新移植上游 ROS 1 EGO。
> 目标：在保留 ESDF-free Rebound、三次 B-spline、L-BFGS 与现有飞行安全机制的前提下，提升规划参考的动力学可实现性、重规划交接质量和系统鲁棒性。
> 本文是待实施的开发方案，不是已经完成的功能或实验结果。参数建议不是实机安全认证。

## 0. 给 Codex 的工作指令

请直接在当前仓库修改代码，而不是只给建议或伪代码。先审计本地真实实现，再按本文分阶段交付。优先完成 P0、P1、P2；后续模块独立开关、独立测试，不要一次性重写全部系统。若某项依赖缺失或测试无法运行，记录原因、已完成内容与剩余风险，不得把未运行测试标记为通过。

- 首先执行 `git status --short`、`git rev-parse HEAD`、`git branch --show-current`、`git ls-files`，记录基线提交；保留用户已有修改，不执行 reset、clean、强制 checkout 或 push。
- 先读取现有 `AGENTS.md`（如有）、README、launch、YAML、CMakeLists、package.xml、消息定义及测试。用 `rg` 和 `git ls-files` 定位下面的函数/文件，本文未确认的路径以本地为准。
- 不修改 FAST-LIO2、PGO 的坐标语义，不引入回环校正到局部规划闭环；不绕过 PX4Ctrl 安全状态机，不修改 MRAC 自适应律和增益，不放宽现有推力/倾角保护来让测试通过。
- 保留现有 topic、消息语义、启动流程和默认行为。新功能默认关闭，提供独立实验 profile；不要启用真机自动起飞、自动解锁或自动部署。先离线测试，再 SITL；实机由用户另行审核。
- 每阶段先写测试或复现脚本，再修改实现；输出文件清单、关键公式、参数变化、测试命令与真实结果。不要捏造实验数据，不要吞掉失败或无限重试。
- 允许为必要的内部接口添加字段或辅助类，但跨包接口变化必须兼容旧版或明确版本化。避免引入不必要的求解器、ESDF、新依赖或并行框架。

## 1. 项目基线与源码定位

系统链路：

```text
MID-360 + FAST-LIO2 → 局部点云/里程计（lidar 规划坐标系）
                         ↓
                EGO 局部地图 / FSM / Rebound / B-spline
                         ↓
                  traj_server → PositionCommand
                         ↓
                 ego_position_command_adapter.py
                         ↓ (px4_local_ned)
                  controller / PD-MRAC
                         ↓ (attitude quaternion + normalized thrust)
                   PX4 姿态/角速度内环
```

PGO 仅用于全局地图及优化路径，不应令局部实时里程计或规划参考发生跳变。

已知当前分支实现：

- `src/ego/bspline_opt/src/bspline_optimizer.cpp`：`calcFeasibilityCost()` 使用三维速度、加速度、jerk 模长的平方超限惩罚；Rebound 和 Refine 均应检查可行性代价接入。
- `src/ego/bspline_opt/src/uniform_bspline.cpp`：B-spline 数据结构、求导、物理限制与可行性校验相关代码。
- `src/controller/src/px4ctrl_node.cpp`：外环 PD-MRAC、速度超限制动、水平 jerk 限制、加速度模长限制、推力与倾角可行域投影；Attitude Offboard。
- `src/controller/config/px4ctrl_gra_mid360.yaml`：目前公开版本为 SITL profile，`hover_thrust=0.864`、`max_thrust=0.95`、`min_thrust=0.08`、`max_tilt_deg=30`、`max_acceleration_mps2=6.0`、`max_tracking_speed_mps=2.8`。
- `planner_manager.cpp`、`ego_replan_fsm.cpp`、`traj_server.cpp`、`grid_map.cpp`、`ego_position_command_adapter.py`、`bringup.launch.py`：请在本地通过文件名查找。之前分析显示已有实测状态重规划、末端纠偏、点云历史保留、参考 blend 和碰撞复检；这次远程部分文件未能重新读取，必须先确认本地是否已实现、是否有新变化。

```bash
rg --files | grep -E 'bspline_optimizer|uniform_bspline|planner_manager|ego_replan_fsm|traj_server|grid_map|ego_position_command_adapter|bringup.launch|px4ctrl_gra_mid360'
rg -n 'calcFeasibilityCost|checkFeasibility|setPhysicalLimits|reallocateTime|refineTrajAlgo|planFromCurrentTraj|planTerminalCorrection|collisionFree|EmergencyStop|safeAStarStep|cloud_hit_time_sec_|reference_blend|acceleration_preview' src
```

当前公开 README、launch、YAML 可能不同步。实际运行参数以运行时 dump 和启动覆盖为准，不能将文档值当成实机能力。记录 `ros2 param dump`、topic 类型、frame_id、时钟来源和各阶段频率。

## 2. 实施优先级

| 阶段 | 内容 | 优先级 | 验收依据 |
|---|---|---|---|
| P0 | 基线复现、日志和约束单元测试框架 | 必须 | 旧版可复现，记录提交与配置 |
| P1 | 四旋翼专用速度/推力/倾角约束 + 统一时间重分配 | 核心 | 梯度正确，整段轨迹通过统一校验 |
| P2 | 延迟补偿的实测状态重规划 + 定时交接 | 核心 | 初始状态匹配改善，失约安全回退 |
| P3 | 导数一致的轨迹交接及边界条件检查 | 高 | 交接可行、连续性与实际偏差可量化 |
| P4 | 预测碰撞校验、制动轨迹与失败保护 | 高 | 旧轨迹不安全时不盲目续飞 |
| P5 | 地图时效、非各向同性膨胀和 A* 分辨率策略 | 中 | 不把未知误判为已清空，狭窄通道回归 |
| P6 | 末端纠偏、重规划频率和控制接口协同 | 中 | 减少纠偏振荡、重复规划和参考失配 |
| P7 | 消融实验、性能与文档整理 | 必须 | 对照报告可复现；没有虚构数据 |

## 3. P0：建立基线和可观察性

1. 确认坐标系：`lidar` 是局部规划世界系还是传感器系，Z 是否向上、重力方向是否固定；确认 FAST-LIO odometry 的 twist 表达在 child_frame 还是 world。仅按真实消息契约做一次旋转，不得重复转换。确认到 PX4 NED 的变换及 EKF reset 处理。
2. 基线编译与测试。先 `colcon list` 确认包名及依赖，使用当前项目文档要求的外部 workspace overlay；不要假定所有依赖在单仓库内。
3. 建立每次规划唯一 `plan_id`、参考 `traj_id` 与日志关联。记录规划起始状态、目标、约束 profile、是否通过、失败原因、各阶段耗时、轨迹切换计划时刻与实际时刻。
4. 记录原始 B-spline 的 p/v/a/j、适配器之后的参考、实际 odometry 和 PX4 local position、控制器 requested/feasible acceleration、saturation flags、归一化推力与倾角。统一时间戳并注明各自坐标系。
5. 用已有 P03 等脚本（如本地存在）复现基线；保留原始 bag/CSV、配置、环境、seed、提交 hash。P03 若是控制器单点实验，不得当成规划器避障对照证据。

建议日志使用现有 debug topic 扩展或新诊断 topic；不要在 100 Hz 控制环中逐帧输出大量 console 日志。使用 steady clock 量运行耗时，ROS clock 量轨迹执行时间，仿真暂停、倍率、时间回跳均显式处理。

## 4. P1：四旋翼动力学感知轨迹优化（核心改进一）

### 4.1 统一模型及坐标系

以下公式在右手、Z 向上、重力方向已对齐的规划世界系中成立。定义 $e_3=[0,0,1]^T$，$a$ 是平移加速度（含重力作用后的实际运动加速度，不是 IMU specific force）。若规划系不是重力对齐的 Z-up，必须在统一的重力对齐坐标系中计算约束，再通过旋转链式求导回传梯度。

忽略气动阻力的近似动力学：

$$m a=T b_3-mg e_3,\qquad f=a+g e_3,\qquad T=m\|f\|_2.$$

这里 $b_3$ 是推力方向单位向量，不能与 PX4 FRD 机体正 z 方向混淆。

若使用 NED（Z 向下），对应的推力向量为 $a-g e_3$，垂直向上分量为 $g-a_z$；不要直接把 Z-up 公式应用于 NED。

### 4.2 速度约束

$$\|v_{xy}\|_2\le v_{xy,max},\qquad -v_{down,max}\le v_z\le v_{up,max}.$$

允许水平各向同性、垂向上下不对称。这是任务/运行速度约束，不是单凭电机推力可推导出的绝对速度极限。必要时保留当前三维合速度安全上限，防止水平与垂直同时接近各自极限而超过 PX4Ctrl 的三维超速阈值；规划器应预留跟踪余量。

### 4.3 推力与倾角约束（参考加速度）

定义 $F_{max}=T_{max}/m$、$F_{min}=T_{min}/m$（m/s²）。令 $f_z=a_z+g$。

基本上界：

$$\|a+g e_3\|_2\le F_{max},\qquad \|a_{xy}\|_2\le f_z\tan\theta_{max},\qquad f_z>0.$$

为了给控制反馈、扰动和姿态变化留余量，第一版采用显式保守规划包络（凸约束）：

$$\|f\|_2\le F_{plan},\qquad \|a_{xy}\|_2-f_z\tan\theta_{plan}\le0,\qquad f_z\ge F_{z,plan,min}.$$

取 $F_{plan}\le F_{max}$、$\theta_{plan}\le\theta_{max}$、$F_{z,plan,min}>0$ 且 $F_{z,plan,min}\ge F_{min}$。最后一个是保守的垂向下界，它蕴含推力模长下界，但不是与 $\|f\|\ge F_{min}$ 等价；不要使用非凸的模长下界再宣称凸包证明成立。可以叠加旧的 $\|a\|_2\le a_{software}$ 及明确的上下加速度软限制。确保悬停 $a=0$ 严格处于规划可行域内部，否则拒绝该配置。

现有控制器的简化归一化推力模型：

$$F_{max}\approx g\frac{u_{max}}{u_{hover}},\qquad F_{min}\approx g\frac{u_{min}}{u_{hover}}.$$

当前公开 SITL 参数给出 $F_{max}\approx10.79$ m/s²，纯向上最大加速度约 0.98 m/s²，定高最大水平加速度约 4.49 m/s²（未预留反馈余量）。现有 1.5 m/s² 三维规划上限可能包含不可实现的向上参考。以上是控制器近似模型，不是推力台或真机标定；不要直接外推至不同电池、载荷、推力曲线。不要修改 hover_thrust 来掩盖不足。

### 4.4 推荐参数设计（新参数名为提议，按现有命名风格调整）

建立一个共享的 `FeasibilityLimits` / `QuadrotorFeasibility` 配置对象及纯计算 helper，供 optimizer、manager、validator、终端纠偏和桥接轨迹共用。参数由 manager/统一 loader 校验后传入，避免各个类重复 declare 或各自读取不同限值。

| 参数（建议） | 单位/含义 | 初始策略 |
|---|---|---|
| `feasibility/mode` | `legacy_norm` / `quadrotor` | 默认 legacy_norm |
| `feasibility/v_xy_max` | m/s | 旧规划速度上限作基线 |
| `feasibility/v_up_max`, `v_down_max` | m/s | SITL 实验可先用更低垂向值，由测试定值 |
| `feasibility/v_total_max` | m/s | 兼容控制器合速度保护，可配置启用 |
| `feasibility/gravity` | m/s² | 与控制器一致 |
| `feasibility/hover_thrust`, `thrust_min`, `thrust_max` | 归一化值 | 从同一 profile 显式传入 |
| `feasibility/thrust_reserve` | m/s² | 从 $F_{max}$ 中扣除，按可用推力余量标定 |
| `feasibility/tilt_plan_deg` | deg | 小于控制器倾角上限 |
| `feasibility/vertical_force_min` | m/s² | 大于零且不小于 $F_{min}$ |
| `feasibility/a_software_max` | m/s² | 旧加速度上限或更保守值 |
| `feasibility/j_max` | m/s³ | 保留原有 jerk 上限 |
| `feasibility/weights/*` | 无量纲权重 | 独立配置，记录单位尺度 |
| `feasibility/validation_tolerance` | 无量纲 | 数值误差容差，不用于放宽物理余量 |

若要提供更严格的反馈余量，设可能的加速度修正 $\|\delta a\|\le d$，则保守充分条件可取：$\|f\|\le F_{max}-d$、$\|a_{xy}\|-f_z\tan\theta_{max}\le-d\sqrt{1+\tan^2\theta_{max}}$、$f_z\ge F_{min}+d$。这是对球形修正不确定集的几何收缩；不要宣称真实反馈误差必定在该集合内。第一版可先用独立推力、倾角余量；严格收缩模式另行实验，不重复计算同一余量。对配置中的 NaN、非正值、越界角度、无悬停裕量一律 fail fast。

### 4.5 B-spline 导数控制点

均匀三次 B-spline（节点间隔 $h>0$）：

$$V_i=(Q_{i+1}-Q_i)/h,$$
$$A_i=(Q_{i+2}-2Q_{i+1}+Q_i)/h^2,$$
$$J_i=(Q_{i+3}-3Q_{i+2}+3Q_{i+1}-Q_i)/h^3.$$

若存在非均匀 knot、局部时间伸缩，最终校验必须使用真实 knot 的求导结果，不可一律套均匀差分。优化器仅在确认均匀参数化时使用上式，否则明确拒绝或实现正确导数矩阵。

对三次 B-spline，速度/加速度导数基函数为非负且和为 1；jerk 在各 knot span 内常值。若所有导数控制点都满足相应凸可行域，则整段对应导数满足约束。这是保守充分条件，不是必要条件。对 jerk 在 knot 边界的跳变，仅保证各 span 的 jerk 模长，不保证 jerk 连续（C3）。

### 4.6 修改 `calcFeasibilityCost()`：代价及解析梯度

定义 $[x]_+=\max(0,x)$，每个违反量 $c$ 使用 $w[c]_+^2$。建议统一无量纲化：$c=g_i(x)/s_i$，$s_i$ 为正的物理尺度（速度、加速度、jerk），从而避免不同单位的 cost 难以调权。legacy 模式必须保持原代价及梯度，不擅自改变旧权重。

新模式违反量（先给未归一化的 $g_i$）：

| 对象 | $g_i(x)\le0$ | $\nabla_x g_i$（超限时） |
|---|---|---|
| 水平速度 | $\|V_{xy}\|-v_{xy,max}$ | $(V_x,V_y,0)/\|V_{xy}\|$ |
| 上升速度 | $V_z-v_{up,max}$ | $e_3$ |
| 下降速度 | $-V_z-v_{down,max}$ | $-e_3$ |
| 总速度（可选） | $\|V\|-v_{total,max}$ | $V/\|V\|$ |
| 推力上限 | $\|A+g e_3\|-F_{plan}$ | $(A+g e_3)/\|A+g e_3\|$ |
| 倾角 | $\|A_{xy}\|-(A_z+g)\tan\theta_{plan}$ | $(A_x/r,A_y/r,-\tan\theta_{plan})$，$r=\|A_{xy}\|$ |
| 垂向推力下界 | $F_{z,plan,min}-(A_z+g)$ | $-e_3$ |
| 软件加速度限值（可选） | $\|A\|-a_{software}$ | $A/\|A\|$ |
| jerk | $\|J\|-j_{max}$ | $J/\|J\|$ |

对归一化 cost，梯度为 $2w[g_i]_+\nabla g_i/s_i^2$。对每个导数控制点 $D_i=h^{-k}\sum_{j=0}^k b_j Q_{i+j}$，链式法则：

$$\nabla_{Q_{i+j}}J=h^{-k}b_j\nabla_{D_i}J.$$

其中一、二、三阶系数分别为 `[-1,1]`、`[1,-2,1]`、`[-1,3,-3,1]`。

实现要求：

- 提供单个纯函数 `evaluateDerivativePenalty(...)` 返回 cost、gradient、每项 violation；统一 Rebound/Refine 调用，保留现有 optimizer 变量索引与固定边界控制点。
- 范数零点不可除零。仅在超限时求梯度；倾角项可能在水平范数为零且 $f_z<0$ 时超限，使用合法零水平子梯度或一致的平滑范数，并由垂向项恢复；校验器仍用真实范数。数值测试避开不可微点，并额外测试这些点有限性。
- 软惩罚不是硬约束。L-BFGS 成功不代表可执行；每条新轨迹最终必须经过独立校验。
- 不允许为通过优化把起点、终点已固定的边界条件静默改成别的值。若实测起点已超出规划包络，报告 start-infeasible，转入专门的受控恢复/制动策略；不能靠放宽安全包络掩盖。

### 4.7 修改 `UniformBspline` 和 planner manager：统一最终验证

建立 `FeasibilityReport`（实际命名可调整），包含是否通过、最大速度/升降速度/推力需求/倾角/jerk、最大归一化违反量、违反项、控制点索引和 span。对每个真实导数控制点调用同一约束模型，并补充离散采样诊断以便绘图。

- 检查 knot 数量、递增/合法重数、duration、有限性、边界条件、地图边界及终点误差。
- 在 Rebound 后、Refine 后、重拟合后、terminal correction 后、连接/制动候选轨迹发布前统一验证。失败不得覆盖 active trajectory。
- 校验容差采用很小且量纲一致的数值误差尺度；规划余量另设，避免容差与安全余量混用。

### 4.8 重做时间重分配（不能直接沿用旧公式）

旧的纯模长约束可用 $r=\max(1,V/v_{max},\sqrt{A/a_{max}},\sqrt[3]{J/j_{max}})$。新推力约束有重力偏移，不能将 $\|a+g e_3\|$ 简单按 $1/r^2$ 缩放。

对于纯时间伸缩且几何控制点不变：

$$v'=v/r,\quad a'=a/r^2,\quad j'=j/r^3,\quad f'=g e_3+a/r^2.$$

速度分项及 jerk 可直接给出保守初始 r；推力、倾角、垂向下界以统一 validator 判断。只要悬停严格位于凸可行域内部，纯缩放的加速度沿 $a\rightarrow0$ 线段收缩，满足约束后更大的 r 仍满足，因而可用有界倍增找上界，再二分最小可行比例。若增加非凸约束，不能假定单调。

建议实现：

```text
1. 由速度/jerk/软件加速度计算 r_low >= 1。
2. 检查纯伸缩后的全部导数控制点，若不可行则在 max_time_scale 内倍增。
3. 找到可行上界后有界二分（固定迭代数/容差）。
4. 根据伸缩后的采样点重新拟合，并保持真实指定的初末 p/v/a。
5. Refine；重新验证边界、可行性与碰撞。
6. 失败则受限增加时间或重新初始化；达到次数或时间预算后返回失败。
```

重拟合会改变控制点及边界状态，不能认为纯伸缩的单调性仍成立。必须逐次完整校验，保留当前最多尝试次数或显式参数；不得无限重试。对从静止到悬停、非零初速度、起点已超限、终点速度为零分别测试。

### 4.9 P1 单元测试与验收

- legacy 模式：相同输入下代价、梯度、可行性结果与基线一致（浮点容差）。
- 方向旋转：水平速度约束对绕 z 轴旋转不变；上下速度符号正确；NED/Z-up 转换后约束等价。
- 物理样例：悬停通过；纯向上超过推力上限失败；定高水平超倾角失败；同时水平+垂直各自不大但联合超推力失败；低垂向力失败；jerk 超限失败。
- 对每项解析梯度和组合代价做中心有限差分（例如 h_fd=1e-6，结合数值量级调整；在平滑区域相对误差目标 1e-4）。随机种子固定；覆盖极小范数、临界值、非法 dt 和 NaN。
- 每条正常候选轨迹通过统一 validator；软惩罚成功但校验失败必须拒绝；重拟合不得覆盖固定边界。
- 记录每项约束 violation、计算时间、重试次数；与基线对照，不以盲目增大代价权重代替检查。

## 5. P2：考虑规划执行延迟的实测状态预测重规划（核心改进二）

### 5.1 明确时间语义

至少区分：里程计采样时刻 $t_m$、规划开始 $t_0$、优化结束 $t_f$、预定切换 $t_s$、实际生效 $t_a$。从 odometry 到执行的预测时间 $\tau=t_s-t_m$，包含状态年龄、计算与通信/交接时间，不只是 L-BFGS 耗时。不得把 wall-clock duration 直接加到暂停或非实时倍率的 ROS 仿真时钟上。

### 5.2 第一版预测器（恒速度、恒加速度可选）

$$\hat p(t_s)=p_m+v_m\tau+\tfrac12\hat a_m\tau^2,$$
$$\hat v(t_s)=v_m+\hat a_m\tau,\quad \hat a(t_s)=\hat a_m.$$

恒速度模式令 $\hat a_m=0$ 用于传播；规划初始加速度可以单独使用可靠的滤波加速度或旧参考加速度，需明确这两种语义。加速度优先从时间同步且坐标正确的状态估计取得；若只能从 odom 速度差分，用低通滤波、异常 dt 拒绝、噪声限幅、有效性标志及 reset。不要把未经旋转和去重力的 IMU 数据直接视为运动加速度。预测不可靠时使用恒速度或拒绝预测；不是直接将预测位置强制裁剪进地图。

可在第二版加入基于上一条参考/控制输入的状态传播，但必须通过实测评估，不能将控制器请求加速度当作真实加速度。保持短预测窗口并评估不确定性；超出可接受状态年龄/预测时域时回退。

### 5.3 延迟估计与定时切换协议

建议新增 `replan/prediction_enabled`（默认 false）、`prediction_model`、`max_state_age_sec`、`max_prediction_sec`、`switch_lead_sec`、`max_switch_lateness_sec`、`max_switch_position_error`、`max_switch_velocity_error` 等参数。具体默认值先根据 P0 日志的 p50/p95/p99 延迟确定，而不是假设固定 100 ms；固定 lead 用于第一轮对照。在线估计可基于有界滚动分位数/EMA 加安全缓冲，受最小/最大范围限制，不随每帧剧烈波动。

- 规划开始时固定不可变快照（odom stamp、p/v/a、地图 generation、目标 generation、active traj ID）并确定 $t_s$；不要在优化过程中读取不断变化的同一状态对象。
- 优化成功后发布候选轨迹及预定 start_time；确认当前 B-spline 消息是否已有 start_time/traj_id，优先复用，不足时添加向后兼容的候选/诊断协议。
- `traj_server` 维护 active 与 pending 两条轨迹，未来起始的 pending 不得提前替换 active；在 $t_s$ 前继续发布安全的 active 轨迹，不能输出全零参考或无条件停发。
- 在提交和切换前重新检查候选 ID、目标是否过期、最新 odom 和地图、预测状态偏差及旧轨迹剩余安全窗口。FSM 与 server 必须使用明确的接受/拒绝/生效反馈，不能各自认为自己已切换；没有可靠同步协议时不要宣称无缝交接。
- 若计算超过预定时间、旧轨迹不能安全覆盖等待窗口、候选过期、实际状态与预测差距超阈值、时钟回跳或地图/目标已变，拒绝该候选并按安全策略继续旧轨迹、重新规划或受控制动。禁止简单把过期轨迹时间戳改成 now，因为那样边界状态仍不匹配。
- 处理并发：明确 single-thread executor 下回调阻塞影响；需要 worker 时使用只读快照、generation ID、有限队列和取消/忽略旧任务机制，避免数据竞争。不把旧计算结果覆盖到最新目标。

### 5.4 测试与验收

- 预测器单测：静止、恒速、恒加速度、Z-up/NED、陈旧 odom、dt=0、异常加速度、仿真暂停/时钟回跳。
- 注入确定性规划延迟（仅测试/SITL，禁止生产 sleep 阻塞控制回调），例如 0/20/50/100/200 ms；同时覆盖优化提前完成、超 deadline、旧轨迹即将结束、目标更新、地图变化。
- 计算 $e_p^{switch}=\|p_{new}(0)-p_{meas}(t_a)\|$、$e_v^{switch}=\|v_{new}(0)-v_{meas}(t_a)\|$。另记录预测误差 $\|\hat p(t_s)-p_{meas}(t_s)\|$，使用时间对齐的插值数据，禁止混淆误差定义。
- 记录新旧参考的 p/v/a 跳变量、切换延迟、候选拒绝率、规划成功率与任务时间；预测方案是否改善由配对实验决定。若延迟很小或测量噪声大，可能不优于简单实测重规划，保留 legacy 模式。

## 6. P3：导数一致的轨迹交接（高优先级）

P2 只改善新参考与执行时实际状态的匹配，不保证旧、新参考连续。此项单独解决交接。不要把现有 controller 的 p/v/a 独立 smoothstep 插值当成严格 C2 轨迹。

### 6.1 先审计真实边界条件

对均匀三次 B-spline 的当前标准非夹持 knot 约定，初端条件为：

$$p_0=(Q_0+4Q_1+Q_2)/6,\quad v_0=(Q_2-Q_0)/(2h),\quad a_0=(Q_0-2Q_1+Q_2)/h^2.$$

可显式求：$Q_1=p_0-h^2a_0/6$，$Q_0=p_0-hv_0+h^2a_0/3$，$Q_2=p_0+hv_0+h^2a_0/3$。末端按实际 knot 同理。若本地 `parameterizeToBspline` 采用最小二乘且起终约束仅近似满足，先量化残差；必要时改为固定控制点、消元或等式约束拟合，保留优化边界固定方式。非均匀或夹持 knot 必须按实际基函数推导，不可硬套。

### 6.2 交接策略

当旧参考和实测状态不同，无法同时让同一瞬间的新参考精确等于二者。明确优先策略：

- 偏差小：使用预测实测状态规划，允许受控且经过评估的参考切换误差。
- 需要严格参考 C2 连续时：构造有限时长的五次多项式过渡段，起点匹配旧参考在 $t_s$ 的 p/v/a，终点匹配新候选轨迹在后续某时刻的 p/v/a；同时重新评估真实跟踪误差和过渡时域内的安全性。必要时整体重规划，不要仅拼接后强行执行。

五次桥接 $p_b(t)=\sum_{k=0}^5 c_k t^k$，由六个边界条件解出；输出 v/a/j 均由同一多项式求导。对于一般 blend，若 $p=(1-s)p_o+s p_n$，则 $v=(1-s)v_o+s v_n+\dot s(p_n-p_o)$，$a=(1-s)a_o+s a_n+2\dot s(v_n-v_o)+\ddot s(p_n-p_o)$；漏掉交叉项就不导数一致。若用 blend，优先五次 smoothstep 令首尾 $\dot s=\ddot s=0$。

桥接必须经过动力学、jerk 和碰撞校验（可转 Bernstein 导数控制点做凸包充分验证，或做解析极值/保守区间界；不要将稀疏采样说成硬保证）。桥接时长有上限，不能为了平滑把无人机带入障碍。原控制器保护继续保留，检查是否触发二次 blend 或 acceleration preview 导致参考偏离；不未经测试关闭它们。

验收：记录左右极限的 p/v/a 差；严格 C2 模式下按数值容差验证；有限差分检查采样 p/v/a 导数一致性；极端跟踪偏差时拒绝不安全桥接。

## 7. P4：碰撞校验与动态可行制动

### 7.1 更可靠的最终及在线碰撞检查

先复核已有 `collisionFree()` 是否整段、端点、地图外、未知、起始占据都检查，避免重复实现。当前基于速度和地图分辨率的离散采样只能降低漏检概率。

建议分阶段改进：

- 对轨迹每个 knot span 使用真实导数控制点的速度上界 $V_b$，对时间区间 $\Delta t$ 有位移上界 $V_b\Delta t$；检查端点并使用 conservative supercover/DDA，或查询以某采样点为中心、覆盖整个对应时间区间的安全包围球/盒内所有占据体素，必要时自适应细分。单独检查 chord 穿越体素仍不能保证弯曲轨迹不碰撞，需额外曲率/偏离界或上述区间包围方法。
- 复用已膨胀地图，但明确膨胀包含的机体尺寸、定位误差和跟踪余量，避免双重膨胀与遗漏；地图外与未观测区域按显式策略处理，不把它们默认为安全。
- 规划采用地图快照或同步读取；发布前以及 active trajectory 执行中复检最新地图。检查未来时间窗覆盖规划/切换/制动延迟，动态障碍场景不能把静态地图证明外推到未来。

### 7.2 失败回退与制动轨迹

已有把多个控制点置为当前位置的 Hold 只是静止参考，不等同于可执行制动。先检查现有 FSM emergency stop 与 PX4Ctrl 状态机的职责。

- 正常候选失败：只有 active 轨迹在剩余执行和制动窗口仍安全、状态有效时才允许继续。
- 若存在安全制动走廊：以实测/预测状态初始化 jerk 受限减速轨迹（可采用现有多项式/B-spline 或有界 S-curve），目标末速度、加速度为零，终止位置根据速度、可用方向加速度和空间确定；不能直接令当前位置瞬间成为静止终点。
- 所有制动候选同样受 P1 约束和 P4 碰撞验证，估算简单 $d\ge v\tau+v^2/(2a_b)$ 只作为初筛（忽略 jerk、初加速度、三维耦合），最终以实际制动曲线/保守界校验。
- 若无安全候选、状态/地图无效、旧轨迹已失效，则通过现有安全机制请求合适的 failsafe/悬停/降落，由既有控制器与飞控处理；不要未经用户验证新造降落点策略，也不能保证所有紧急情形可无碰撞停止。

测试：高速遇新障碍、低推力余量、无安全通道、规划失败/超时、地图断流、起点占据、低高度制动。测试场景中不得通过直接禁用碰撞检查来让任务成功。

## 8. P5：LiDAR 地图与 A* 鲁棒性（选做，基线确认后实施）

### 8.1 历史命中体素时效

现有近期命中保留（之前分析约 4 s）有利于 MID-360 稀疏非重复扫描；但旧动态障碍可能残留，点云断流时简单 TTL 清空会错误地把未知区域当自由空间。

- 区分 occupied/free/unknown（若现有地图二值表示，先明确扩展是否必要）；分别记录 last_hit、last_observed 和 map freshness，按时钟语义处理过期。无有效点云时维持安全的未知/保守状态并触发 freshness fault，不因为时间到了就全部放行。
- 仅当传感器原点、位姿、时间和射线语义可靠时，才考虑显式 free-space raycast；FAST-LIO world_cloud 若为历史累积图/下采样而非单帧观测，不能直接把每个点当当前射线终点。先确认实际 topic 数据含义。
- 采用局部 active voxel 索引、时间桶等增量清理以减少全图扫描，但先 profile；评估内存、CPU 和更新延迟，不随意修改地图语义。

### 8.2 机体几何及安全余量

复核水平/垂直膨胀是否按真实半径计算，尤其固定垂向 ±1 voxel 是否足够。以机体外接半径/高度、姿态范围、定位误差、跟踪误差与体素量化误差定义保守膨胀；可采用水平半径+独立垂向半径或椭球/圆柱。参数单位明确 m→voxel 取 ceil；不要把 optimizer `dist0` 与占据膨胀简单等同。

### 8.3 A* 分辨率

已有 `safeAStarStep()` 会随搜索段跨度增大步长，可能漏掉窄通道或跨越薄障碍。先核对节点边/对角连接碰撞检查；确保长步长沿边查占据（supercover），避免 corner cutting。若粗搜索失败或路径清距不足，采用有界多分辨率重试、缩短局部搜索段或局部扩大节点池；不要无限增大 100^3 节点池。保持实时预算和失败返回。

测试：点云遮挡/恢复、点云停更、静态墙、动态障碍移走、薄墙、横梁、窄通道、地图边界。记录误占据、地图更新耗时与规划失败原因。

## 9. P6：末端纠偏与规划—控制协同（选做）

### 9.1 末端精确到点

先复用并验证已有 `planTerminalCorrection()`。若已经使用 minimum-jerk 五次轨迹，不要重新实现同一功能。增加/复核：

- 实际位置误差、实际速度以及参考终点均满足条件并持续稳定时间后才宣布到达；进入/退出容差采用滞回，避免噪声反复触发。
- 纠偏适用距离与速度受限；初始条件采用最新可靠状态，保留 P2 时间语义；五次多项式按固定 T 的六边界条件构造，拟合后重新检查误差、碰撞及 P1 动力学约束。超过范围走普通 Rebound 重规划。
- 限制纠偏次数、总时间及最小重试间隔；失败返回可观察原因，不能永久纠偏或将未到达记为成功。
- 目标容差应由定位/跟踪精度和任务需求决定，不把 0.05 m 配置当成实测精度。

### 9.2 重规划调度

保留碰撞紧急触发优先级；对非紧急 tracking deviation、进度、目标变化等增加滞回、最短重规划间隔和合适阈值，避免每次里程计微扰重新初始化导致追踪目标不断后退。记录 trigger reason、实际进度、任务时间。不可用节流掩盖真实碰撞事件。

### 9.3 轨迹适配器与外环约束一致性

审计 `ego_position_command_adapter.py` 中的参考加速度限幅、jerk 限制、0.15 s 预览（具体值以当前启动为准）、坐标转换及 PX4Ctrl 的 blend。若适配器单独修改 a 而不修改 p/v，则 p/v/a 不再对应同一条数学轨迹；将其标注为控制前馈修正，不能称作规划轨迹本身。

- 分开发布/记录原始规划参考与实际下发参考；统一 frame/time。若要保留预测前馈，先检查预览加速度是否仍位于规划/控制包络，并保留反馈余量；单独开关做消融。
- 若需要完整时间前视轨迹，则从同一 B-spline 在同一前视时刻求 p/v/a，而不是把 a 单独前移后宣称 p/v/a 一致；需要重新评估轨迹跟踪与时序。
- 可将控制器饱和率/跟踪误差作为规划保守度或速度调度的输入，但必须有界、慢变化、带滞回，且不改变硬安全上限。第一轮仅记录，不自动修改 MRAC 参数或硬件能力。
- 对不同载荷/电池状态的推力模型，先独立标定；不要由跟踪误差直接推断真实最大推力。更复杂的姿态角速度、力矩/转速和气动约束属于后续研究，P1 只是平移模型近似。

## 10. P7：实验与消融设计（必须）

### 10.1 对照版本

至少以本地当前版本 B0 为基线。若需要比较上游 ROS1 EGO，应使用同场景/同控制器/同地图的可比移植或在离线输入重放中切换约束策略，不能用不同传感器与控制器的结果归因算法改动。若实现 `legacy_componentwise` 作为仅离线或 SITL 的对照，明确它只模拟逐轴约束差异，不代表完整原版 EGO。

| 实验组 | P1 | P2 | P3 | P4+ |
|---|---|---|---|---|
| B0 当前版本 | 关 | 关 | 关 | 原有机制 |
| B1 动力学约束 | 开 | 关 | 关 | 原有机制 |
| B2 延迟预测 | 关 | 开 | 关 | 原有机制 |
| B3 两核心改进 | 开 | 开 | 关 | 原有机制 |
| B4 交接增强 | 开 | 开 | 开 | 原有机制 |
| B5 后续增强 | 开 | 开 | 开 | 逐项开关 |

保持相同场景、目标、初始条件、地图输入/分辨率（除专门地图实验）、控制器与参数、仿真 seed、任务超时。必要时同时报告任务时长、路径长度和成功率，防止仅靠降低速度获得较低 RMSE。记录所有失败样本；不只挑成功轨迹。先 smoke test，再按资源选定重复次数（建议每场景每组至少 10 次作为初始实验计划，若不足如实说明，不冒充统计显著）。

### 10.2 场景

- 空场水平直线、XY 对角线、斜向上升/下降、急转弯：分离速度方向、推力倾角耦合和 jerk。
- 狭窄门洞、连续障碍、横梁：测试静态避障与垂向膨胀。
- 重规划时人为注入有界计算延迟：测试预测初始误差与交接。
- 旧轨迹跟踪偏差、目标附近残余误差：测试真实到点及桥接。
- 新障碍出现、地图断流、定位重置、规划超时：验证回退与故障行为（仿真）。

### 10.3 指标定义

| 指标 | 计算/注意事项 |
|---|---|
| 原始参考峰值 | max $\|v_{xy}\|$、升降速度、$\|a\|$、$\|j\|$；用原 B-spline 的导数，不用限幅后数据替代 |
| 推力/倾角需求 | $\|a+g e_3\|$、$\operatorname{atan2}(\|a_{xy}\|,a_z+g)$；注明模型与坐标 |
| 约束违反率 | 超限时间/有效轨迹时长；分项记录、离线按 span 或足够保守采样；保留 rejected 候选统计 |
| 控制器饱和率 | saturation_flags 非零时间/有效 tracking 时长；分别记录各 bit，使用时间加权而不是单纯计数（采样不均匀时） |
| Tracking RMSE | $\sqrt{\sum_k\|p_{ref,k}-p_{actual,k}\|^2/N}$（等间隔时）；注明原始/下发参考、坐标及时间对齐方式 |
| 交接误差 | 新参考初始与实际状态偏差，以及新旧参考 p/v/a 跳变量，二者分别报告 |
| 到点误差/稳定时间 | 相同目标容差、速度容差和持续时间，报告任务超时/未达标 |
| 规划耗时 | 每次调用 p50/p95/p99、最大值、deadline miss rate（注明计时方式） |
| 规划与任务成功率 | 分母包含所有尝试；规划成功与任务成功分别统计 |
| 障碍物距离 | 若有仿真真值，报告机体到障碍物距离；占据地图估计与真值分开 |
| 任务耗时/路径长度 | 记录是否因降速、重复重规划或纠偏变长 |

生成 CSV/JSON 与可复现绘图脚本（Python/matplotlib），输出原始/改进对照曲线及单位、阈值。不要使用人为绘制的示意曲线作为实测结果。

## 11. 构建、回归与交付

示例命令（包名和 overlay 以本地为准）：

```bash
source /opt/ros/jazzy/setup.bash
# source 实际 FAST-LIO2、Livox、px4_msgs 等依赖 workspace
colcon list
# 先构建本次涉及的包与依赖；确认 controller 是否是正确顶层包
colcon build --packages-up-to controller --symlink-install
source install/setup.bash
# 确认测试包名后运行对应测试，必要时包含 ego 各包
colcon test --packages-select <实际修改的包名> --event-handlers console_direct+
colcon test-result --verbose
# Python adapter 如有改动，运行已有 pytest / lint 或新增测试
```

保留现有编译器标准，使用现有 gtest/ament 测试框架；如需新增依赖记录原因。SITL 只能在确认仿真 profile、飞控连接、独立安全环境后由用户或明确授权的环境运行；不要连接真机执行测试。缺少 ROS/PX4/Gazebo 时提供可运行命令及未验证清单，而不是伪造通过结果。

每阶段交付：

1. 代码变更及独立开关；原默认路径仍可运行。
2. 测试文件、测试命令及真实结果；失败原因。
3. 更新 launch/YAML/README/算法文档，同一参数在所有入口语义一致。
4. 输出 `docs/ego_enhancement_report.md`，列出基线 commit、代码路径/函数、公式、配置、实验数据位置、已完成/未完成事项及限制。
5. 最终 `git diff --stat`、`git diff --check`、必要的源码审查，不自动提交或推送，除非用户授权。

## 12. 最终完成标准

P1 与 P2 不能只写一两个函数：P1 要贯通代价、解析梯度、统一 validator、时间重分配、launch 与全部候选轨迹；P2 要贯通状态时间戳、预测、未来开始时刻、pending/active 切换、失约回退与测试。P3-P6 以本地实际缺陷为依据实施，若现有实现已满足目标，保留并补测试即可。

完成不是指每项新算法一定优于基线，而是实现正确、配置一致、行为可观测、旧模式可回退、测试可复现。性能改善、真实飞行安全及学术原创性都需要进一步证据。禁止为了得到更好的数字而放宽约束或删掉失败记录。

## 13. 参考源码（供 Codex 对照；本地代码优先）

- 当前仓库：[px4ctrl_ws2](https://github.com/thunderchanger66/px4ctrl_ws2)
- [当前优化器](https://github.com/thunderchanger66/px4ctrl_ws2/blob/main/src/ego/bspline_opt/src/bspline_optimizer.cpp)
- [当前 UniformBspline](https://github.com/thunderchanger66/px4ctrl_ws2/blob/main/src/ego/bspline_opt/src/uniform_bspline.cpp)
- [PX4Ctrl](https://github.com/thunderchanger66/px4ctrl_ws2/blob/main/src/controller/src/px4ctrl_node.cpp)
- [当前 SITL YAML](https://github.com/thunderchanger66/px4ctrl_ws2/blob/main/src/controller/config/px4ctrl_gra_mid360.yaml)
- 原版：[ZJU-FAST-Lab/ego-planner](https://github.com/ZJU-FAST-Lab/ego-planner)

本规范中优化器、UniformBspline、PX4Ctrl 与 SITL YAML 的公开路径已重新确认；manager/FSM 等本轮远程访问部分返回 404，具体路径和现有行为必须以 Codex 本地审计为准。本文没有修改、编译或运行源代码。
