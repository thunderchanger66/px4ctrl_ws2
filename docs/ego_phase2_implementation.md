# EGO 第二阶段：实现与代码修改

> 历史阶段记录。本文中的多配置启动命令已由 [当前单配置流程](../README.md) 取代。

基线：`px4ctrl_ws2` 的本地 `main`，HEAD `dc5335ce3ebbe9d687fe6722057511969b1c0f6c`，带上一轮未提交的工作区改动。以启动和编译时的本地源码为基线。未提交、推送、切换分支或覆盖上一轮改动。规范中的旧默认项以本地实测覆盖：完整 bringup 原本已是 `quadrotor_sitl`、固定提前量 CV，`rho=2.4`、默认关闭加速度预览。详见 [测试报告](ego_phase2_validation.md)。

| 阶段 | 当前改动 | 主要文件/入口 |
|---|---|---|
| P0 | 审计、实际编译、功能测试、原流程冷启动 10 m 录包。保留第一阶段四旋翼约束、解析梯度、重新拟合与时长验证、CV/CA、X500 NED 适配及 PX4 时间回拨保护。新增轨迹事件时间日志和参数采集。 | `ego_planner/src/ego_replan_fsm.cpp`、`traj_server.cpp`、`scripts/run_ego_sitl_smoke.sh` |
| P1 | 服务器只有一个等待事务；校验活动 ID、事务 ID、相位与截止时间，候选 payload 在 READY 后不被重发覆盖。拒绝跨事务、旧序号、取消后迟到激活；授权后没有 ACK，不假定旧轨迹仍活动。 | `trajectorySwitchCallback`、`switchStatus`、`maintainSwitch`、`recoverFailedSwitch` |
| P2 | 增加严格端点检查和可选的三次样条首段桥接；整条替换轨迹通过同一动力学、碰撞校验才送入协议。 | `trajectory_boundary.h`、`schedulePredictedReplan` |
| P3 | 区分已停止安全保持和运动中制动；有界时长拟合停止轨迹，执行期间复检；失败提交既有 PX4Ctrl 故障入口。 | `planBrake`、`tryBrake`、`escalateBrakeFailure` |
| P4 | 记录准备耗时，增加有界 P95 提前量；原 fixed lead、CV/CA 保留。 | `preparation_latency.h`、`switchStatus`、`schedulePredictedReplan` |
| P5 | 从 PX4Ctrl YAML 派生 EGO 能力参数；约束冲突拒绝启动；实验态禁止热更新能力。修复 Refine 实际只尝试一次及局部检查的问题。 | `phase2_capability.py`、`advanced_param.launch.py`、`refine_optimize` |
| P6 | 对当前膨胀格网做整段保守包围校验；旧轨迹与候选在 PRECOMMIT、DUE 重验。回退只能保留仍有效的活动轨迹。 | `swept_volume.h`、`GridMap::inflatedBoxFree`、`collisionFree[Window]` |
| P7 | 保留近期命中，拒绝过期/倒序点云，回拨清除旧 epoch；粗 A* 校验边段，垂直膨胀可配置。 | `GridMap::cloudCallback`、`AStar::AstarSearch` |
| P8 | 实测位置、参考位置和实测速度均到容差，持续驻留才结案；终端候选受重试数及超时限制；安全重规划不等普通触发冷却。 | `execFSMCallback`、`checkCollisionCallback`、`planTerminalCorrection` |
| P9 | 冷启动小矩阵、原始日志、测试和计算指标；失败与未覆盖项分列。 | `scripts/run_ego_phase2_suite.sh`、`scripts/analyze_ego_phase2.py` |

## 轨迹交接与时间

保留 `/drone_0_planning/bspline`、`/drone_0_planning/pos_cmd`、原有 Switch/Status 消息定义与 QoS。事务由单个 planner/server 会话内单调的候选 `traj_id` 标识，并绑定旧活动 ID、目标代数；地图有变化则使用当前地图复查。`READY → COMMIT → COMMITTED → DUE → ACTIVATE → ACTIVE`。真实激活时间写入 `Status.stamp`，预约时刻仍来自原 OFFER；首条有效输出另记 `EGO_FIRST_OUTPUT`。服务器和 FSM 从同一启动参数取 `0.04 s` 最大迟到，迟到不回放首段：按原时间轴从当前有效曲线时刻继续。duplicate ACTIVE 返回第一次的实际时刻，不再次切换。ROS 时钟倒退使旧待激活事务及旧参考失效；当前方案按冷启动配对运行，单独重启 planner 后的在线 session 重绑定没有实现。

启用 `phase2_c2_bridge` 时，位置/速度/加速度分别以 `1e-6 m`、`1e-6 m/s`、`1e-5 m/s²` 判断数值匹配。差异超出此范围时，用候选自身节点向量建立首三个控制点到 `p(0),v(0),a(0)` 的线性映射 `M`，解 `M ΔP = x_old − x_new`。其余控制点和节点不变，三个首部支撑区结束后严格回到原候选时间轴。因此这一方案是**分段三次 C² 交接**，没有把五次曲线声称成三次精确表示。仅接受基矩阵有效、拟合首边界复检和完整轨迹复检均通过的候选。有迟到时记录真实跳过的时间，C² 结论指预约时间轴上的几何接缝；控制器缓冲、限幅及 ROS 离散输出不能据此称为严格 C²。匹配飞机真实运动状态的门槛与边界数值容差分开。

## 制动与能力模型

制动候选用有效局部位置、速度和有界加速度估计，估计无效时用零加速度假设并在日志中区分。从三次速度 `v(0)=v₀, v̇(0)=a₀, v(T)=v̇(T)=0` 积分可取停止点 `p₁=p₀+Tv₀/2+T²a₀/12`。复用五次多项式生成器与保边界三次拟合；最多 7 个候选，SITL 复测采用 1.9 s 起始时长以减少急切换激发的回摆，时长最多 4 s，预算 12 ms，在发布前复核边界、动力学和空间。超包络初态不截断为伪造的可行状态。停车在位置偏差不超过 0.15 m 且速度不超过 0.10 m/s 后才转保持。若无法验证、制动中失去地图/定位或未能停住，实验 planner 向 `/planning/brake_failure` 通知 opt-in 控制器，后者调用原有 `latch_safety_fault`，由现有配置决定动作。默认启动不订阅该实验故障通知，不改变 PX4 的故障机制。

`phase2_shared_capability` 从当前 controller YAML 读取 `g/u_hover/u_min/u_max`；校验规划倾角不大于控制倾角，计划速度低于超速保护，计划加速度/jerk 不与适配器冲突。保持第一阶段 `f=a+g e_z`（规划 Z-up）和 `f=a−g e_z`（NED）。本配置预留 `0.5 m/s²` 比推力，不自动放松上限，不把它宣称为对任意控制修正的垂直或倾角保证。未更改姿态映射、PD-MRAC 自适应律、增益、FAST-LIO2/PGO 进程或坐标契约。

## 时效、地图与末端

准备耗时取请求到 COMMITTED 的 ROS 时间差，排除约定时刻前等待；计算阶段另用 steady clock。32 个定长样本，至少 5 个后用 `clamp(P95+0.08, 0.12, 0.28) s`；没有样本、回拨或大步跳时时用固定提前量。未准备完成的超时计入耗时下界。估计器不能凭空保证 scheduler 实时性，未对持续倍率变化进行完整建模。

以速度导数控制点的每轴绝对最大值 `B_i` 构造区间中点盒 `p(mid) ± B_i Δt/2`。只有盒中所有体素都未占据且位于有效地图内才接受该段；不能确认时细分至 7 层/1 ms，最多检查 8192 盒，超预算按未证实处理。这是对**当前膨胀体素地图**的保守校验，局部滚动窗口内未命中处仍按原 LiDAR 占据策略处理，落在窗外、超龄、出界或穿越限高/限低区域不作为已证实空闲空间。未增加射线清空或动态物体预测。执行期检查样条终点，但完成任务进入 `WAIT_TARGET` 后不再周期复检悬停点；不能把此前校验外推为无限期安全。A* 保留原节点池与 200 ms 上限；粗边用若干小包围盒遍历，保留原防斜穿角逻辑。默认 LiDAR 保留时长 4 s 与垂直膨胀 1 个体素未放宽。

默认终点判定和调度仍可通过关闭实验开关获得。`phase2_terminal_scheduler` 让现有 0.05 m / 0.20 m/s 判据持续 0.40 s；够慢才尝试 `planTerminalCorrection`，最多三次和 8 s 的终端等待预算。验证不通过明确记录失败，不把转悬停视为完成目标。

## 使用与回退

正常入口仍是 `ros2 launch controller bringup.launch.py`。新增 `phase2_sitl.launch.py` 专供隔离仿真，默认启用 C²、自适应、共享能力、强化碰撞/地图/A*、终端调度；制动默认关闭，可在隔离故障试验显式 `phase2_validated_brake:=true`。也可只给 `bringup.launch.py` 传单项 `phase2_*:=true`。旧/新增 profile 均保留原 `legacy_norm` / `quadrotor_sitl` 选择；不能用同源码 legacy 组代替原版 EGO。
