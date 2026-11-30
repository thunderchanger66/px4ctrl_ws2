# 验证命令和最终状态

日期 2026-11-30。工作区基线：

- `/home/thunder/ego_planner_navigation`，`cdd52a540ab26a4e02ef0ff0e55b2f151f6b705c`
- `/home/thunder/GRA_1/px4ctrl_ws2`，`72165f96a94efc37ef56b78c82e6382dcd23dfcf`

两个工作区分别执行：

```bash
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential --packages-up-to controller
colcon test --executor sequential --packages-select bspline_opt traj_utils ego_planner controller --event-handlers console_direct+
```

最终源码各工作区构建 9 包通过，目标测试各 18 项通过：P1 四旋翼可行域10项、P2状态预测4项、traj_utils 2项、controller integration 2项。Python launch/分析/障碍注入工具均通过 `py_compile` / `bash -n`。`git diff --check` 两工作区均无 whitespace error。

独立轨迹服务器协议使用 `python3 scripts/test_traj_switch_protocol.py`，输出 `PASS: OFFER -> READY -> COMMIT -> DUE -> ACTIVATE -> ACTIVE`。

## SITL矩阵（失败样本保留）

- B0 Legacy 与 B1 Quadrotor，默认 `goal_stability_enabled=false`，目标 `(4,-4,0.5)`，各10次干净重启。planner 接受/目标误差≤0.2m：Legacy 8/10，Quad 7/10；Legacy 9个bag可分析，Quad 9个。成功集PX4-NED RMSE/P95、最终目标误差、速度/加速度/jerk/饱和率详见 `RESULTS.md` 和 `repeated_default/summary.json`。
- 补充 Quad 单次斜向、偏置水平、爬升、下降烟测，均有轨迹接受和bag结果；每个场景仅1次。
- B3 Quad + CV预测 + 动态障碍注入10次：注入脚本10/10运行成功，OFFER 5次、ACTIVE 3次、两次安全停止；handover误差样本按阈值通过。成功率30%，可靠性仍不足。
- B2 Legacy + CV + 动态障碍注入10次没有 OFFER；B2 Quad + CV + 目标更新10次也没有 OFFER。它们记录为触发覆盖未通过，不与B3协议成功混淆。
- P6的`goal_stability_enabled=true`单次B5 smoke 到达目标，最终位置误差0.00575 m；功能默认仍关闭。

所有目标workspace的PX4 SITL、Gazebo、FAST-LIO和MicroXRCEAgent子进程已退出。无真机连接/部署。P7其余急转、窄门、横梁/连续障碍、规划延迟0/20/50/100/200ms、地图断流、定位reset、障碍真值距离和独立B4/B5重复矩阵尚未完成；**此任务不能标记为完整P7完成**。
