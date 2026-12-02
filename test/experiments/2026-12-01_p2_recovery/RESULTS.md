# P2 换轨拒绝后的安全恢复

2026-12-01，按用户提供的日志复现“碰撞触发候选 → DUE 误差/地图拒绝 → 直接进 EMERGENCY_STOP → 制动规划失败并 PX4 锁存”的路径。数据与复跑脚本保存在本目录。

## 日志根因

原 `recoverFailedSwitch()` 会要求旧轨迹从当前时刻到**整条旧轨迹的最终端点**都通过碰撞检查，才允许继续执行。新障碍一旦位于旧轨迹末段，即使当前点和前方数秒仍安全，整条窗口检查也失败，函数立即把 FSM 切到 `EMERGENCY_STOP`。随后 `tryBrake()` 在新地图中找不到满足动态限制和预留净空的制动曲线，于是发布 `/planning/brake_failure`；PX4Ctrl 按现有安全策略锁存 `no_safe_planner_brake`。

用户日志的切换误差 `ep=0.056 m / ev=0.069 m` 本身远低于 0.20 m / 0.40 m 门限，主要无效项不是状态误差。旧版日志只打印误差，缺少具体失败条件，因此无法单凭这两行断定是哪项失败。

## 修改行为

`P2_DUE` 现在分别记录旧轨迹身份、剩余安全前缀、切换时间、状态新鲜度、预测误差、事务状态、地图年龄、候选安全性和当前位置占用情况。候选被拒后取消待切换事务，并按当前障碍地图认证**旧轨迹安全前缀**；当定位与地图新鲜、机体所在体素无障碍，且安全前缀超过紧急规划时间与下一次规划重试时间之和时，保持旧轨迹运行并从当前实测状态再规划。边界条件按以下逻辑决定：

```text
keep_active = 未发生激活状态歧义
           且定位新鲜
           且实时地图新鲜
           且当前位置可通行
           且旧轨迹认证安全剩余时间 > 紧急时间 + 重试窗口
```

状态歧义、地图/定位过期、当前体素被占用或剩余安全时间不足时，仍进入受约束制动；制动不通过就沿用原故障保护。独立安全检查发现当前参考点已在碰撞阈值内时，不能虚构“当前点可停”。已近乎静止且位置在已知安全空闲区时，可以不必拟合额外的制动曲线，后续由 EGO 保持位置轨迹。

## 对抗复测

`inject_switch_candidate_obstacle.py` 使用刚 OFFER 的真实三次 B 样条，在未来候选时间采样器材坐标并注入第二个点云障碍；第一个障碍使当前航迹发出 OFFER，第二个障碍专门使候选 DUE 校验失败。回归结果：

- 原候选被实时地图拒绝，诊断字段为 `candidate:0`（旧版现场日志未记录各校验布尔值，不能从用户贴出的 `ep/ev` 单独推断精确原因）；实际报告 `keep_active=1`，继续飞行并再次规划；
- EGO 打印 `keep_active=1`，旧轨迹认证安全剩余 **2.939 s**，重试门槛 **1.250 s**，因此继续沿旧轨迹并再次规划；
- 后续尝试过的候选仍受新障碍影响，但安全检查持续约束每次重规划。最终安全处理在仍有足够前缀时完成，通过后续轨迹到达更新后的目标：`EGO_TERMINAL goal=2 result=settled error=0.0404 speed=0.0316`；整个回归未出现 `EGO_BRAKE_FAILED` 或 PX4 锁存；
- 结构化门控确认新地图拒绝候选、旧轨迹安全前缀被保留、终点到达、Offboard 健康。见 [验收结果](switch_reject_hold_final/acceptance_recheck.json) 和 [完整 bringup 日志](switch_reject_hold_final/switch_reject/bringup.log)。

一个较早的试验中，连续两次都无法规划时，EGO 执行了验证制动并以 `speed=0.085 m/s` 停稳；它被保留为单独样本。要证明停止后连续健康悬停，当前专用验收脚本要求至少 2 秒 `/px4ctrl/debug` 状态连续有效。

这覆盖了拒绝候选后继续执行、后续仍无法规划时验证制动的链路。它不代表可以在任意障碍几何下强行停住；若地图前方制动廊道被封住，正确行为仍是告警/故障保护。

## 工作空间指向修正与验证

本轮把导航源码只同步到 **`/home/thunder/ego_planner_navigation/src`**。撤回了前轮误加到 `/home/thunder/inspection_ws/src` 的导航副本和对巡检 README、任务脚本、表面产物及已有巡检测试的改动。保留 inspection 项目原有用户修改；`scripts/start_ego_sitl.sh` 仅保留原来已存在的 Gazebo GUI 默认设置，并把其 launch 实际入口改为 inspection 的启动脚本——这个文件在操作前就已是用户改动，不覆盖回 Git 版本。

`ego_planner_navigation` overlay 从清洁生成的 `quadrotor_msgs` 构建成功 9 包；EGO、controller、B-spline、traj-utils 测试 37 个用例全部通过。原巡检启动器 `./scripts/start_ego_sitl.sh --check` 通过。冷启动巡检实际完成受保护起飞、坐标对齐、静态/实时地图接入、只下发一次巡检航点和 EGO 到点。最近一次录包：PX4 稳定到达 6.05 s、三维 RMSE **3.38 cm**、P95 **5.82 cm**、最终 NED 误差 **1.61 cm**；EGO 终端误差 **2.81 cm**、速度 **0.0104 m/s**。指标见 [巡检录包分析](inspection_retest_final/metrics.json)，EGO 日志见 [bringup](inspection_retest_final/bringup.log)。

上一轮误复制到 `inspection_ws/src` 的导航包已经撤除，未改巡检 README、任务脚本、视点算法或场景源码。导航修改现在只位于 `/home/thunder/ego_planner_navigation/src`。为接回该导航包，[巡检启动入口](/home/thunder/inspection_ws/scripts/start_ego_sitl.sh) source `ego_planner_navigation/install/setup.bash`，把巡检目标接到 `/inspection/ego_goal`，另单独启动全局路由，并将静态与实时点云分开。`inspection_ws` 仓库目前只显示 README 和该入口脚本的既有/必要适配改动。

最后确认 Gazebo、PX4、MicroXRCEAgent、FAST-LIO 与 EGO 节点均已退出；本轮没有真机测试。`inspection_ws` 启动器的正常 SIGINT 清理会打印 `Terminated`，本次测试 ROS 节点均已正常退出。
