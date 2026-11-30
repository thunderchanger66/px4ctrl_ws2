# 实验和验收结果

日期：2026-11-30。改动同步到两个工作区：`/home/thunder/ego_planner_navigation`（基线 `cdd52a540ab26a4e02ef0ff0e55b2f151f6b705c`）和 `/home/thunder/GRA_1/px4ctrl_ws2`（基线 `72165f96a94efc37ef56b78c82e6382dcd23dfcf`）。两个目录最初源码/历史存在差异，逐功能适配，保留 PX4Ctrl、bringup 和 MID360 frame/yaw 参数。

两工作区各自 `colcon build --packages-up-to controller --symlink-install` 均 9 包通过；四个测试包 18 项各自通过。独立 ROS server 协议测试通过 `OFFER → READY → COMMIT → DUE → ACTIVATE → ACTIVE`。未连接/部署真机。

## P1：B0/B1 单点重复比较

场景目标 `(4,-4,0.5)`，每次从 PX4Ctrl 稳定悬停启动，分 profile 独立重启 10 次，px4 local NED。统计原则：所有尝试都计成功率分母；连续误差分布只计算 planner 接受且最终 target error ≤0.2 m 的任务；本批最终B0/B1已使用 `goal_stability_enabled=false` 默认值。PX4 NED 跟踪误差以 `/controller/desired_state` 对 PX4 `/fmu/out/vehicle_local_position_v1` 按接收时间戳插值；原始 B-spline 的峰值速度/加速度/jerk 来自 spline 导数控制点，不由 controller 限幅值代替。

| Profile | 尝试 | bag可分析 | Planner接受 | 目标误差≤0.2m | RMSE均值±SD (m) | P95均值±SD (m) | 最大误差均值 (m) | 终点误差均值 (m) | 参考速度峰值均值 (m/s) | 实测速度峰值均值 (m/s) | 参考加速度峰值均值 (m/s²) | 参考jerk峰值均值 (m/s³) | 饱和时间率 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| B0 `legacy_norm` | 10 | 9 | 8 | 8 | 0.0834±0.0098 | 0.1675±0.0230 | 0.2114 | 0.0274 | 1.344 | 1.668 | 0.911 | 3.889 | 0% |
| B1 `quadrotor_sitl` | 10 | 9 | 7 | 7 | 0.0804±0.0061 | 0.1552±0.0091 | 0.2001 | 0.0304 | 1.488 | 1.660 | 0.957 | 3.534 | 0% |

这些是 `goal_stability_enabled=false` 下的默认行为对照。每组 10 次，Legacy 成功 8/10、Quadrotor 成功 7/10；成功样本 RMSE 均值分别 0.0834 m 与 0.0804 m，P95 均值分别 0.1675 m 与 0.1552 m。初始定位和轨迹不是严格配对，且各有 planner reject/无效 bag；结果仅作本机 SITL 探索性比较，不构成统计显著性或性能因果证明。成功到达任务样本的终点误差均值分别约 0.018m、0.029m。所有失败仍保留在原始目录并计入成功率分母。

![PX4 NED误差分布](repeated_default/paired_profile_distributions.png)

逐试次数据：`repeated_default/summary.json` 和各 run 的 `metrics.json`；最终默认批次20次均保存原始rosbag和日志。早期 `repeated_full/` 是终点 dwell 被改为 opt-in 前的历史批次，不用于最终表格。

## 补充方向/高度 smoke 场景

Quadrotor profile 下另做各 1 次单独启动、悬停后发目标的 smoke，包含斜向目标 `(4,-4,0.5)`、偏置水平 `(4,-3,0.5)`、爬升 `(2,0,1.5)`、下降 `(2,-0.5,0.3)`。四次均规划并接受 trajectory，NED 时间对齐的单次 bag 指标：

| 场景 | RMSE (m) | P95 (m) | 最终目标误差 (m) |
|---|---:|---:|---:|
| 斜向 `(4,-4,0.5)` | 0.0784 | 0.1559 | 0.0169 |
| 偏置水平 `(4,-3,0.5)` | 0.0872 | 0.1743 | 0.0100 |
| 爬升 `(2,0,1.5)` | 0.0711 | 0.1498 | 0.0233 |
| 下降 `(2,-0.5,0.3)` | 0.0863 | 0.1858 | 0.0095 |

这些是探索性 smoke，各 1 次，没有严格配对或重复统计；下降点结果只说明软件仿真命令完成，不构成低空实飞安全验证。原始 bag 和 log 在 `scenarios/`。

## P2：延迟预测与切换

动态障碍 B3 Quad profile 重启10次，注入程序均成功，planner 共发出 5 个候选，3 个完成 ACTIVE，handover率 30%，另有 2 次安全停止。成功切换位置误差均值/最大 `0.0162/0.0354 m`，速度误差均值/最大 `0.1183/0.2460 m/s`。这证明路径可运行，但 3/10 的 handover rate 不能满足可靠性验收。失败 candidate、重验证和安全 hold 日志保留在 `repeated_b3/`。

B2 Quadrotor + CV 的目标更新触发10次并发送目标更新，0次形成 P2 OFFER；Legacy + CV 的动态障碍触发10次，10次注入成功，但也0次形成 P2 OFFER。两组均记为 B2 未通过触发覆盖/候选产生验收，不能以 B3 成功替代 B2。日志分别在 `repeated_b2/`、`repeated_b2_obstacle/`。需继续定位为何没有进入可预测的 REPLAN_TRAJ 分支。

## P6 opt-in 及方向/高度 smoke

`goal_stability_enabled` 现默认关闭。显式启用并设置 dwell 0.40 s 的 B5 单次 smoke 到达 `(4,-4,0.5)`，终点误差 0.00575 m，RMSE 0.03385 m、P95 0.08758 m。Quad profile 另对斜向、偏置水平、爬升和下降目标各做1次 smoke，均有 bag 和NED指标，列于 `scenarios/`。这些不是重复统计，且 B4/P3 bridge 和 B5/P4–P6 整体独立消融尚未做。

## 失败与记录边界

P1最终默认开关关闭的10次/profile中，Legacy 8/10、Quad 7/10达到目标阈值；失败原因包括起始定位/规划初始化/动力学重定时 reject。B3 P2动态障碍10次中5次无 offer，2次未完成切换并进入安全停止，3次切换成功；两个B2触发批次各10次都没有offer。P2成功样本 bag 约 3.4秒，包含切换前后短窗，不能与完整 P1 任务 RMSE 直接比较。饱和时间率按 debug flags 的时间加权统计，当前成功 bag 为 0；该比例不覆盖 bag 之外的生命周期。障碍真值距离不报告，因为当前模型没有记录与机体几何对齐的最小距离流。

完整的 B0–B5 全矩阵、多种空场/窄通道/横梁场景的重复、规划延迟0/20/50/100/200ms、地图断流、定位 reset、障碍真值和独立 B4/B5 消融仍未全部完成。故严格地说，规范第10节 P7 全部验收仍未满足；不能停止/宣称完成完整研究矩阵。实现、测试结果、公式和风险在 `docs/ego_enhancement_report.md`。

延迟矩阵结果：`delay_matrix_final/summary.json`（0–200 ms，协议握手均通过）。

复现分析：`python3 scripts/analyze_ego_rosbag.py BAG_DIR --bringup-log LOG --goal-lidar 4 -4 0.5 --output metrics.json`；试验入口 `scripts/run_ego_sitl_smoke.sh`；P2注入 `scripts/inject_sitl_obstacle.py`。`p2_repeated_metrics.json` 和 P1 JSON 提供逐run记录。
