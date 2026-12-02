# controller：EGO + PX4 PD-MRAC 控制

当前默认 `px4ctrl_node` 已替换为 PX4Ctrl 原目录中的 filtered-trend PD-MRAC 外环。包名、`controller/msg/DesiredState` 输入、`/controller/desired_state`、`/px4ctrl/status`、`/px4ctrl/debug`、PX4 姿态/推力输出、EGO 适配器和 `manual_goal` 命令保持现有接线。

## 启动当前 MID-360 + EGO 流程

PX4/Gazebo 和 FAST-LIO2 启动后：

```bash
cd ~/GRA_1/px4ctrl_ws2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch controller bringup.launch.py
```

目标仍在 EGO 的 `lidar` 规划帧：

```bash
ros2 run controller manual_goal 4.0 -4.0 0.5 --auto-yaw
```

完整 bringup 使用 `config/px4ctrl_gra_mid360.yaml`。EGO 参考上限为 `1.0 m/s`、`0.8 m/s²`、`2.0 m/s³`。控制器保持 `30°` 最大倾角、`6.0 m/s²` 最大加速度、`6.0 m/s³` 水平 jerk 上限，悬停时水平 jerk 上限为 `4.0 m/s³`。适配器保留 `1.8 m/s²` 加速度保护和 `5.0 m/s³` jerk 保护，使用同一时刻的 EGO 参考。规划参数集中在 `config/ego_mid360.yaml`；制动失败调用已有的 PX4Ctrl 故障入口。

`/controller/pd_mrac_state` 发布 MRAC 扰动估计、位置/速度模型误差、自适应矩阵范数和滤波误差范数。

Near a stationary trajectory reference, PX4Ctrl adds smoothly weighted
horizontal velocity damping and fades motion-adapted gains over time. This
avoids a hard gain reset when a short correction crosses the hold threshold.
During regular flight, the same PD-MRAC law and thrust/tilt safety limits apply.
