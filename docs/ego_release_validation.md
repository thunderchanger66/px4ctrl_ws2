# MID-360 X500 单配置收敛与回归

日期：2026-12-01。基线为本地 `px4ctrl_ws2` 的 `main`，Git HEAD `dc5335ce3ebbe9d687fe6722057511969b1c0f6c` 加上已有未提交的第二阶段变更。保留两轮历史报告与录包。使用 ROS 2 Jazzy、原 MID-360 X500、现有工厂地图和 FAST-LIO2；没有修改外部 PX4/Gazebo 或 FAST-LIO2/PGO 源码、没有部署真机。

## 唯一运行版本

`ros2 launch controller bringup.launch.py` 直接启动规划器、轨迹服务器、FAST-LIO2→EKF2 桥、参考转换、控制器和自动起飞。实验 launch、旧动力学 profile、预览加速度、自适应调度实验和旧速度扫描入口从当前运行树移除。仅允许选择 XRCE 端口和是否启动 RViz。规划配置集中到 [`ego_mid360.yaml`](../src/controller/config/ego_mid360.yaml)；比推力包络共享 [`px4ctrl_gra_mid360.yaml`](../src/controller/config/px4ctrl_gra_mid360.yaml) 中的重力及推力标定。参数矛盾启动即报错，运行时禁止单边修改飞行包络。

保留 **1.5 m/s、1.5 m/s²、4.0 m/s³** 上限，固定 CV 提前 **0.20 s**，最大迟到 **0.04 s**。此前 1.5 m/s 的直线跟踪误差低于 2.0 m/s；固定 CV 已重复完成飞行，自适应小窗试验未达到有效样本数。该组合是当前实测下的工程选择，未宣称全地图或所有速度中的全局最优。`PD-MRAC` 公式和增益、PX4 本地 NED 接口、坐标转换、安全投影和归一化推力标定保持不变。

## 关键处理

- 统一使用四旋翼约束和膨胀格网整段检查。常规定时切换执行 C² 接续，失败后只在旧轨迹仍通过当前位置、地图时效、剩余段校验时继续；授权状态存疑按故障处理。点云时间戳、粗 A* 的边检查、终端落点和任务完成后仍在保持的端点都继续检查。
- 悬停参考已经进入目标容差时先让控制器收敛，避免过早生成纠偏；仍有残差时使用有界低速纠偏，总观察预算 8 s。稳定到达仍需同时满足参考、位置和速度，并持续 0.40 s。这里区别于外部统计的 0.10 m / 0.15 m/s。
- 制动先验证动力学和额外跟踪走廊。相对已膨胀地图再保留 `±0.32 m` 水平每轴及 `±0.12 m` 垂向；这些值是当前 SITL 的工程余量，不替代机体几何证明。飞行期间实时对照测得位置和剩余路段；只有持续满足走廊安全，才允许在曲线结束后继续收敛（最多 4 s）。停车条件仍为速度 ≤0.10 m/s、位置残差 ≤0.15 m，新增 0.40 s 持续确认。走廊被新障碍破坏、地图/定位失效、未找到解或收敛超时，触发原 PX4Ctrl 安全入口；规划器锁定后不接受新任务。没有用更宽的位置/速度判据换取通过。

## 实测

每轮先关闭上一轮启动的 Gazebo、PX4、XRCE、FAST-LIO2 和 ROS 节点，再从悬停开始录包。指标在 PX4 本地 NED 中计算，位置误差在目标至稳定到达窗口内对齐参考和反馈。最终误差为末次有效本地位置到目标的误差。速度与加速度峰值来自 PX4 本地定位。

| 工况 | 稳定到达 | 跟踪 RMSE / P95 | 最终误差 | 沿线超调 | 峰速 / 峰加速 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 10 m 直线 `(10,0,0.5)` | 13.97 s | 0.050 / 0.092 m | 0.018 m | 0.019 m | 1.467 m/s / 1.058 m/s² |
| P03 `(4,-4,0.5)` | 7.29 s | 0.136 / 0.219 m | 0.016 m | 0.031 m | 1.679 m/s / 1.447 m/s² |
| 10 m 动态膨胀点云，确认送达规划器 | 12.04 s | 0.071 / 0.119 m | 0.011 m | 0.021 m | 1.522 m/s / 1.112 m/s² |

单配置制动试验中，触发时 PX4 反馈速度 0.861 m/s，规划曲线 2.318 s / 1.162 m。PX4 本地 NED 第一个连续 0.50 s 低速段从触发后约 2.83 s 开始；这不是最终停止确认。EGO 依据 FAST-LIO 实测位置与速度 在 6.253 s 通过持续停稳判定，残差 0.048 m，速度 0.078 m/s。此前同一走廊机制的诊断试验也通过（6.064 s、0.073 m、0.083 m）。故障注入任务本来就不会继续飞到 10 m，因此通用到点分析中的 `failed` 不能用来否定制动结果。

动态点云确认组记录到预计进入膨胀障碍前 5.18 s 提出新轨迹，两次有效换轨（包括一次实际激活三次桥接），终点无需纠偏。第一轮只见录包器收到点云而没有足够规划器处理证据，因此没有列为避障通过；确认组等待规划与录包双订阅并录制膨胀地图。动态试验为点云注入，无真实几何碰撞间距。各行单次试验；P03 途中误差仍高于直线，不能用终点误差掩盖。

制动走廊破坏组在制动开始后注入点簇，约 2.59 s 后规划器报告 `brake tracking corridor lost`，PX4Ctrl 同步锁定 `no_safe_planner_brake`。这轮验收的是**确认发现失去安全余量并及时转故障**，不是要求继续跟踪或完成目标。另一次故障消息只匹配到录包订阅者，未计为有效故障测试；复测要求 2 个匹配订阅者。

## 核验与复现

```bash
cd ~/GRA_1/px4ctrl_ws2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to controller
source install/local_setup.bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test \
  --packages-select controller ego_planner bspline_opt traj_utils --return-code-on-test-failure
python3 scripts/test_phase2_capability.py
bash scripts/run_switch_delay_matrix.sh /tmp/ego-release-protocol

out=$(mktemp -d /tmp/ego-release.XXXXXX)
EGO_TEST_GOAL_X=10 EGO_TEST_GOAL_Y=0 bash scripts/run_ego_sitl_smoke.sh "$out/straight"
python3 scripts/analyze_straight_tracking.py "$out/straight" --require-settled
```

构建通过 9 包，四个包内现有测试加新增 brake_failure 集成用例共 25 个测试用例通过；两项配置校验、五组协议时延和单独的 `/clock` 回拨均通过。`brake_failure` 回归确认即使连续收到新参考，控制器也停止发送 Offboard 姿态设定点。`git diff --check` 通过。数据和日志见 [`metrics.json`](../test/experiments/2026-12-01_ego_release/metrics.json) 所在目录。
