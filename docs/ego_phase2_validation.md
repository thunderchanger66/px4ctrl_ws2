# EGO 第二阶段：构建、离线测试与 SITL 验证

> 历史阶段记录。本文中的多配置启动命令已由 [当前单配置流程](../README.md) 取代。

日期：2026-12-01（Asia/Shanghai）。基线：本地 `main` HEAD `dc5335ce3ebbe9d687fe6722057511969b1c0f6c` 加已有未提交修改。Gazebo Harmonic `gz-sim 8.11.0`、ROS 2 Jazzy、PX4 `c61b778e2dd6d1b958097bb62db6124cb1ddb36e`、FAST-LIO2/PGO `7d6052d0d044ac6cd18084d5fc54bbfd65b35c27`。使用现有 GRA MID-360 / X500，以及 `factory_world_2026.9.22.sdf`。未使用真机，未修改 PX4 或 FAST-LIO2 工作空间。仿真 launcher 未暴露固定随机种子，记录每轮悬停初态；不能把单次差异都归因于算法。

日志及录包目录：`test/experiments/2026-12-01_ego_phase2/`。根文件包括 baseline SHA/状态清单、阶段构建输出与汇总 JSON；每个 SITL 工况下有启动日志、运行时参数、目标、退出码及 MCAP。大型录包保留在本地，不进入 Git。P0 实时参数转储未赶上基线试验关闭，保留基线启动日志、源配置和记录；D 组运行时转储可核对同类型设置，不能替代 P0 原始 dump。历史 SHA `72165f9` 早于第一阶段规范提交，但没有拿它跑飞行，真实对照是此次 P0 的本地版本，A 组是同源消融。

| 阶段 | 实际验证 | 状态 |
|---|---|---|
| P0 | 9 包 `colcon build`、4 包功能回归、10 m 冷启动基线录包 | PASS |
| P1 | 旧版在新 `ACTIVE` 时间戳断言上失败；修后 0/20/50/100/200 ms 握手回归，覆盖竞争、漏 COMMIT、非法节点、即时替换后的迟到 ACTIVATE、ROS 时间回退 | PASS；未完成独立 planner 重启的在线重绑定 |
| P2 | 非均匀三次样条起末边界、接缝连续性与未修改后段测试 | PASS（离线）；是否飞到了桥接分支见下表 |
| P3 | 反向、耦合速度、有加速度初态的拟合端点；G / D-brake 故障场景见下表 | 离线端点 PASS；实飞保护仍依赖现有定位和 PX4 状态 |
| P4 | 32 样本分位窗的冷启动、长尾、限幅、淘汰与重置；CV/CA 基础测试 | PASS（离线）；单个 10 m 任务不够建立 5 样本在线窗 |
| P5 | 两个 Python 测试覆盖标定派生及 5 种冲突；已有动态包络、解析梯度、坐标转换与时长相关测试 | PASS；H 首轮遇到参数锁阻止声明，修正后重跑 |
| P6 | 薄障碍、短区间、预算用尽；旧轨迹窗口和候选用实时地图复查 | PASS（离线）；不等于量到真实几何间距 |
| P7 | 用实际 ROS 点云和 GridMap/A* 跑稀疏历史保留及粗边避碰 | PASS；未做长期滚动建图/所有窄通道覆盖 |
| P8 | 最终构建、功能测试、实际到点/终端事件日志 | 见实测结果；没有通过放宽目标容差使任务通过 |
| P9 | 隔离冷启动分别测功能消融、完整实验、障碍变化和制动对照 | 见实测结果与限制 |

## 复现

```bash
cd ~/GRA_1/px4ctrl_ws2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to controller
source install/local_setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test \
  --packages-select controller ego_planner bspline_opt traj_utils --return-code-on-test-failure
bash scripts/run_switch_delay_matrix.sh /tmp/ego-phase2-protocol
python3 scripts/test_phase2_capability.py

out=$(mktemp -d /tmp/ego-phase2.XXXXXX)
bash scripts/run_ego_phase2_suite.sh "$out" D H
python3 scripts/analyze_ego_phase2.py "$out" > "$out/metrics.json"
python3 scripts/plot_ego_phase2_metrics.py "$out/metrics.json" "$out/metrics.png"
```

在当前已有 SITL 进程停止后才开始下一组。例子 `D H` 是最短的对照；可选择 A/B/C/D/E/F/H/G 或障碍 `H-obstacle`、制动关闭对照 `D-brake`。脚本启动固定的本机隔离 DDS 域、Gazebo 分区和 XRCE 端口，并按进程组清理。关闭制动且主动注入紧急事件的 D-brake 是故障对照，不是正常目标到达组。

## 统计口径

从悬停后目标进入录包或日志的首条规划事件开始，按包接收时间对齐适配后的 NED 参考与 PX4 本地位置，计时以 `/clock` 为准。稳定到达采用三维误差 ≤0.10 m 且速度 ≤0.15 m/s 并至少保持 1 s 至试验结束；与 EGO 自己的 0.05 m 目标判定分别记录。采样峰值不等于原始样条导数控制点的最大值或硬件实测。轨迹激活由真实实际时间减预约时刻，首条新参考独立差分。制动/保护组报告临界时刻后速度、距离和回退，不计为正常任务失败率或成功率。

## SITL 实测：10 米直线

每行 1 次冷启动；目标 `(10,0,0.5)`，规划速度均设 1.5 m/s。阶段初次 H 因参数声明顺序启动失败，修正重试结果列在表中；保留退出码。A–F 不启用 P6 实验包围盒；P1 共同启用，兼容的全段采样保护仍在。下表不宣称统计显著。

| 组和配置 | 稳定到达 (s) | RMSE / P95 (m) | 最终误差 (m) | 实际峰速 / 峰加速 (m/s, m/s²) | 激活 / OFFER |
|---|---:|---:|---:|---:|---:|
| P0 · 本地历史工作区固定 CV | 13.73 | 0.041 / 0.083 | 0.015 | 1.60 / 1.07 | — |
| A · legacy / 无预测 | 15.26 | 0.103 / 0.194 | 0.029 | 1.65 / 1.33 | 0/0 |
| B · quadrotor / 无预测 | 12.02 | 0.064 / 0.164 | 0.013 | 1.52 / 1.05 | 0/0 |
| C · legacy / 固定 CV | 13.60 | 0.051 / 0.097 | 0.017 | 1.72 / 1.34 | 1/1 |
| D · quadrotor / 固定 CV | 13.08 | 0.048 / 0.081 | 0.002 | 1.45 / 0.97 | 1/1 |
| E · D + C² | 15.79 | 0.059 / 0.104 | 0.012 | 1.48 / 0.95 | 1/1 |
| F · D + 自适应（冷启动） | 13.68 | 0.050 / 0.103 | 0.020 | 1.60 / 1.09 | 1/1 |
| H · 集成，制动关闭 | 16.71 | 0.055 / 0.103 | 0.014 | 1.53 / 1.01 | 1/1 |
| H-obstacle · 集成 + 途中注入点簇 | 17.78 | 0.062 / 0.110 | 0.014 | 1.49 / 1.05 | 1/1 |

D 组本次比 H 组快，且本次 RMSE 更低；H 候选只激活一次，但增加了一次实际终端纠偏。H 的 3.6 s 额外耗时不能被忽略。F 窗口只有 1 个有效准备样本，仍使用固定 0.20 s，不能据此声称自适应收益。E、H 的常规切换走直接 C²，预约接缝 p/v/a 残差打印为 0。H 实际激活迟到 9 ms；首次新输出单列，详见 JSON。H-obstacle 拒绝一条没有通过复检的桥接候选，后续换轨到达，未验证实际物体最小间距。

本地采集汇总见 [metrics.json](../test/experiments/2026-12-01_ego_phase2/metrics.json) 和 [实测对照图](../test/experiments/2026-12-01_ego_phase2/straight_comparison.png)。


## SITL 实测：制动验收未通过

在直线已经运动时注入 `/planning/emergency_stop`。该试验的成功定义是停住或明确升级故障，不能按 10 米目标到达指标读数。两次 G 都成功生成并激活了动力学和地图校验通过的制动参考，但没有在 1 s 的结束观察期内满足实际停止条件。两次均确认 PX4Ctrl 收到失败通知并锁定 `no_safe_planner_brake`。因此，**通过的是不合格结果的检测及升级；没有通过的是实际制动停车验收。**

| 工况 | 数据 | 结果 |
|---|---|---|
| D-brake，原静止保持 | 触发速度 0.881 m/s；连续 0.5 s 低于 0.10 m/s 的区间从 4.93 s 开始；停止前对触发点最大偏移 0.773 m | 原保护对照，不是动力学制动 |
| G 首次 | 计划 1.290 s / 0.559 m，CV 下加速度估计未启用；PX4 NED 参考停止后仍回摆 | 不满足停止判据，触发现有故障路径 |
| G 复测 | 启用初始加速度估计，计划 1.900 s / 0.969 m；2.902 s 时实际位置残差 0.225 m、速度 0.168 m/s | 不满足 0.15 m、0.10 m/s 停止判据；未放宽限制，实验开关保持默认关闭 |

复测原始输出见 `brake_followup/G/quadrotor_sitl/`，分析见 [brake_followup_metrics.json](../test/experiments/2026-12-01_ego_phase2/brake_followup_metrics.json)。没有把故障保护触发后的着陆或低速样本计为制动成功。

## 最终检查与边界

- 最终构建 9 包通过。四个包共 25 个实际功能测试用例通过；另有 2 个共享能力配置用例、5 组握手时延测试及 1 个 ROS 时钟回退用例通过。最后改动仅涉及制动生成与观测的 EGO 代码，重新编译与测试成功，记录见 `brake_followup_build.log` 和 `brake_followup_test.log`。
- H 的真实激活迟到 9 ms，首条新参考迟到 19 ms；规划 steady 耗时在本轮 H 的 2 次规划内最大 0.882 ms。P95/P99 放在 JSON，样本数不足以代表长尾。未将 ROS 仿真时间混入计算计时。
- 线飞和障碍场景验证了直接 C²、候选拒绝和可达目标收尾。三次桥接本身只有离线正向通过样本；未测到桥接成功激活。未完成自适应与 CA 的在线充分样本对照、真值碰撞距离、全地图窄通道、长时间悬停再校验或独立重启配对测试。这些项目未计为通过。
- 为保持常用路径简单，平时继续用 `bringup.launch.py`；需要研究性对照时使用 `phase2_sitl.launch.py` 或 D/H 两组脚本。没有修改 PD-MRAC 增益、提高速度或放宽任何保护来做出更好的表格。
