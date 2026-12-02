# EGO 第二阶段：代码变更索引

> 历史阶段记录。本文中的多配置启动命令已由 [当前单配置流程](../README.md) 取代。

- `src/ego/ego_planner`：`traj_server.cpp` 管理执行侧事务与真实时间；`ego_replan_fsm.cpp` 管理规划侧事务、旧曲线安全窗口、制动与终点调度；`planner_manager.cpp` 复用现有曲线生成和动力学验证，统一检查正常/桥接/制动/终端轨迹。三个小型纯计算头文件承载边界、延迟与包围校验，便于测试。
- `src/ego/bspline_opt`：Refine 的碰撞采样覆盖全曲线，使用实际速度导数上界定义间隔，最多三次修正；保留 Rebound、L-BFGS 及动力学代价梯度。
- `src/ego/plan_env`、`src/ego/path_searching`：增加膨胀地图盒查询、新鲜度、点云 epoch 处理与粗 A* 边检查；保留点云话题和节点池。
- `src/controller`：实验 profile 从现有控制器 YAML 派生能力；实验态锁定参数，故障升级重用现有安全入口。没有改增益、控制律、姿态通道或 NED 转换。
- `scripts/`：`run_ego_phase2_suite.sh` 一次一组启动、采集、关闭；`analyze_ego_phase2.py` 汇总数据、失败与缺失；原协议脚本新增竞争、缺 COMMIT 和激活时间回归。`test_phase2_capability.py` 检查共享能力冲突。
- 兼容：未改 ROS 消息布局。在切换状态消息中，`ACTIVE.stamp` 修正为实际激活事件时间；使用预约时间的下游应读 OFFER 中的 `trajectory.start_time`。

公式、开关、回退和局限见 [实现说明](ego_phase2_implementation.md)；编译、离线和 SITL 结果见 [验证记录](ego_phase2_validation.md)。
