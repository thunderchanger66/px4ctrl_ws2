# 直线规划与控制链联调记录

日期：2026-12-01（Asia/Shanghai）。使用工厂场景、MID-360 X500、Gazebo Harmonic、FAST-LIO2 和 PX4 SITL。全过程仅仿真。规划、消息接口、时钟和巡检接线的原理见 [直线链路重构](../../../docs/straight_chain_refactor.md)。每组飞行从独立启动和稳定悬停开始，完成后回收本组进程。

## 如何判断是哪里在摆

沿首条 EGO 参考位置到目标在水平面上的连线，分别计算 EGO 参考和 PX4 估计的垂直投影。把 EGO 与适配器按相同 ROS 时间戳配对，检验 `NED = (lidar_y, lidar_x, -lidar_z) + 平移`；实测平移取日志中的四位小数。控制侧直接读取 PX4Ctrl 的 `position_error` 并投影为横向误差。另外采到仿真基座真值时，以其飞行窗口首末点的连线评价机体实飞路径形状，单独标明口径。RMSE/峰值按稳态到达前窗口计算，不用长时间悬停数据稀释。

| 共用的 10 m 目标 | EGO 参考峰值横偏 | PX4 峰值横偏 | 三维跟踪 RMSE | PX4 稳定到达 |
| --- | ---: | ---: | ---: | ---: |
| [旧版，较差组](baseline_acceptance.json) | 12.65 cm | 9.82 cm | 5.75 cm | 24.37 s |
| [旧版，较好组](baseline_release.json) | 2.48 cm | 3.66 cm | 1.47 cm | 19.26 s |
| [快速直线候选，无横向补偿](straight_scurve/chain.json) | 浮点精度内共线 | 9.91 cm | 4.84 cm | 12.04 s |
| [快速直线候选，加横向补偿与时间修复](certified/straight/chain.json) | 浮点精度内共线 | 9.16 cm | 4.56 cm | 12.08 s |

上表保存迭代数据，不将较差的候选作为最终质量结论。同戳适配残差低于 0.1 mm，约等于平移日志精度。快速候选组中，机体真值的最大横向偏差约 12.36 cm；PX4 横向误差峰值约在参考启动后 3 s，靠近从加速进入巡航的阶段。彼时 yaw 变化已经很小，不能单独把结果归因于自动 yaw。不同冷启动存在悬停初始差异，表格不用于推导某个控制参数的独立效果。

## 验收和测试证据

- 通用门槛沿用上一轮：健康 Offboard；限值来自实际执行 B 样条导数控制点；PX4 最终误差 ≤6 cm；直线 RMSE ≤7.5 cm、P95 ≤14 cm、PX4 稳定到达 ≤23 s、EGO 严格完成 ≤28 s；P03、避障、制动、失去 FAST-LIO 和低目标均保留原有各项门槛。
- 10 m 共线质量门槛：参考横向峰值 ≤0.01 mm、PX4 横向 RMSE ≤3.5 cm、PX4 横向峰值 ≤8 cm、Gazebo 真值相对实飞首末点连线的峰值 ≤12 cm。现有脚本可逐项记录。
- 新直线分支需通过单元用例的共线、单调、零端点速度/加速度，与最终动力学、碰撞校验。点云注入分成两个时机：起步段验证碰撞触发的及时替换（允许用原有安全即时分支），后段单列以验证碰撞触发的 **定时** 交接；都要能将首个输出 ID 与触发记录对应起来。
- `px4ctrl_ws2`：构建 9 包成功；四个规划和控制测试包通过（见 [colcon 日志](test_stability.log)）。本次最终目标为 `ego_planner_navigation/src`，不改巡检任务/场景源码。完整巡检入口测试见 P2 恢复报告。

### 最终配置的实飞仿真

| 冷启动场景 | PX4 稳定到达 | EGO 严格完成 | PX4 三维 RMSE / P95 | PX4 最终误差 | 实测峰速 / 峰加速度 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [10 m 无障碍](stability/straight/chain.json) | 12.86 s | 14.19 s | 3.38 / 5.96 cm | 1.84 cm | 1.023 m/s / 0.503 m/s² |
| [10 m 中途注入障碍](stability/obstacle/bringup.log) | 17.44 s | 22.01 s | 3.57 / 6.51 cm | 1.09 cm | 0.960 m/s / 0.692 m/s² |
| [10 m 起步即遇障](stability/obstacle_entry/bringup.log) | 23.81 s | 25.27 s | 5.13 / 10.15 cm | 1.79 cm | 1.034 m/s / 0.873 m/s² |

10 m 直线只执行一条参考样条，参考峰值横偏在浮点精度内。PX4 横向 RMSE / P95 / 峰值为 **2.26 / 5.89 / 6.81 cm**；Gazebo 真值相对其飞行首末点连线为 **3.66 / 9.10 / 10.09 cm**；沿线超调为 **2.13 cm**。参考导数控制点给出的速度、加速度与 jerk 上界实测为 **0.963 m/s、0.344 m/s²、0.492 m/s³**。与速度更快的候选相比，横偏降低，代价是多用约 0.8 s。这仍比旧的两个 10 m 样本快；旧版较好的单次三维 RMSE 更低，因此不把此版本称为每个指标上的全局最优。

中途遇障定时候选实际输出比预计碰撞早 **2.752 s**；起步时遇障及时走原有的即时安全替换，实际输出比预计碰撞早 **3.954 s**，随后下一段走定时交接。这里的时间裕量来自原轨迹在膨胀地图上的预测；注入点云没有 Gazebo 实体，不能推导真实最小净空。早期报告中的较慢避障和未满足定时交接的样本均保留，不计入最终三组。详见 [最终三组验收 JSON](stability/acceptance.json)。

同一横向控制与时间链路的前一轮冷启动回归：[P03、途中制动、FAST-LIO 中断、非法低目标](release/acceptance.json) 全部通过。P03 为 10.75 s 到达、5.33 cm RMSE、1.12 cm 最终误差；EGO 制动确认 2.859 s；FAST-LIO 中断正确锁存 `no_safe_planner_brake`；非法高度保持悬停。那轮直线参数是快速候选，最终减小直线加速度的两种遇障路径另按上表验收。

### 时间观测

最终 10 m 组：FAST-LIO odom 10.00 Hz，DDS 外部视觉约 9.84 Hz，PX4 本地位置 50.00 Hz，EGO 参考、NED 参考及 PX4Ctrl 循环均 100 Hz。FAST-LIO 采样到录包 P95 25.2 ms，适配后参考到录包 P95 0.39 ms；测量由本机共用 `/clock` 插值，不能当成端到端物理延迟。`VehicleOdometry.timestamp` 由最近 PX4 反馈提供，`timestamp_sample` 由同步估计映射；最终该组二者之差 P95 20.1 ms、中位 -0.8 ms。小的负值是反馈基准与激光采样不同步以及转换估计造成，不能解释为传感器提前观察。录包的对齐、频率、地图和控制窗口的处理说明见 [链路文档](../../../docs/straight_chain_refactor.md)。

复跑命令：

```bash
EGO_RECORD_TRUTH=true bash scripts/run_ego_engineering_suite.sh /tmp/ego-straight-release straight obstacle obstacle_entry
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
python3 scripts/analyze_straight_chain.py /tmp/ego-straight-release/straight --require-straight-quality
```

### `inspection_ws` 集成复测

导航共用源码按内容校验一致；独立编译 9 个依赖包，并通过本地导航测试和 `./start_sim.sh --check`。最终在新启动的巡检环境通过两张障碍图与 EV 门控起飞，从巡检 `/goal_pose` 发布 `(3,0,0.65)`，确认全局路由只下发 **1 次** `/inspection/ego_goal`，EGO 完成并进入终点悬停。PX4 稳定到达 **6.02 s**，三维 RMSE / P95 **3.70 / 6.47 cm**，最终误差 **1.07 cm**；EGO 确认时 FAST-LIO 误差 **2.57 cm**。见 [巡检启动记录](inspection_stability/start.log)、[巡检 EGO 日志](inspection_stability/bringup.log) 和 [巡检数据](inspection_stability/chain.json)。

两边测试进程均已退出。最终配置下验证的是单航段、两个避障注入工况与巡检单点端到端；完整 12 点拍照、证据覆盖率、长期运行和真机均未在本轮重跑。下一步若要进一步压低峰值，应基于同一时基采集姿态实际值、姿态命令和 Gazebo 真值，对加速阶段的横向响应做多次重复；现有数据不支持直接改 PX4 内环增益或宣称机体始终严格共线。
