# GRA_1 PX4 + FAST-LIO2 + EGO 工作空间

此工作空间中的唯一 ROS 控制器包是 `controller`。当前 `controller/px4ctrl_node` 使用 filtered-trend PD-MRAC 控制律，接收 EGO 轨迹转换后的 PX4 本地 NED 期望状态，向 PX4 发布姿态和推力设定值。旧的固定增益控制器包已移除。

## 构建

```bash
source /opt/ros/jazzy/setup.bash
cd ~/GRA_1/px4ctrl_ws2
colcon build --symlink-install
source install/setup.bash
```

## 运行

按部署流程启动 PX4/Gazebo 和 FAST-LIO2。PGO 当前只发布 `map->lidar` TF/优化路径，EGO 与 PX4 bridge 仍消费 FAST-LIO 局部 `lidar` odometry；除非需要查看回环结果，否则无需为了 P03 单点跟踪启动 PGO。然后启动完整 EGO + 控制链路：

```bash
source /opt/ros/jazzy/setup.bash
source ~/GRA_1/ws_livox/install/setup.bash
source ~/GRA_1/mid360_ws/install/setup.bash
source ~/GRA_1/fastlio2_pgo_ws/install/setup.bash
source ~/GRA_1/px4ctrl_ws2/install/setup.bash
ros2 launch controller bringup.launch.py start_rviz:=true
```

稳定起飞后，在 EGO 的 `lidar` 规划坐标中发送目标：

```bash
ros2 run controller manual_goal 4.0 -4.0 0.5 --auto-yaw
```

这是唯一的 MID-360 X500 SITL 启动入口。EGO 的参考限值固定为 **1.0 m/s、0.8 m/s²、2.0 m/s³**；参数集中在 `src/controller/config/ego_mid360.yaml`，控制与推力标定在 `src/controller/config/px4ctrl_gra_mid360.yaml`。启动时统一校验两层限值。启动选项只用于选择 RViz 和连接端口。

自动隔离测试与录包：

```bash
EGO_TEST_GOAL_X=10 EGO_TEST_GOAL_Y=0 bash scripts/run_ego_sitl_smoke.sh /tmp/ego-straight
python3 scripts/analyze_straight_tracking.py /tmp/ego-straight --require-settled
```

RViz 恢复原来的 `lidar` 固定帧、白底和 Orbit 视角。红线是轨迹服务器已激活的样条，蓝线是 FAST-LIO 估计的已飞路线。临时候选不出现在红线上。

见 [启动、算法流程和限值说明](docs/ego_engineering_workflow.md) 与 [本轮工程验收](test/experiments/2026-12-01_ego_engineering/RESULTS.md)。旧阶段报告保留作历史记录。
