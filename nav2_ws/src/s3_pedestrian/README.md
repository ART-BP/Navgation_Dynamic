# S3 仓储物流仿真与单人横穿基准

## 日常运行仓库场景

使用 Ubuntu 20.04、系统 Python、ROS 2 Foxy 和 Gazebo Classic 11。
首次构建或修改 C++、消息、启动文件后，在 `nav2_ws` 执行

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to s3_pedestrian
```

关闭上一套仿真后，用以下命令启动仓库。默认同时启动 Gazebo、Nav2 和 RViz2。
10 名工人从不同位置自动出发，每个人沿自己的闭合路线连续行走，转弯后接着走下一圈。
正常运行无需调用 `/s3/start` 或 `/s3/reset`。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch s3_pedestrian warehouse.launch.py
```

可在启动命令末尾加 `people:=6` 调整人数，取值 1 到 10。无界面运行加
`gui:=false rviz:=false`。只运行 Gazebo 与跟踪节点加 `nav2:=false`。
单人基准与仓库使用相同的 ROS 话题和服务，请分开启动。

### 仓库布局与观测点

| 区域 | 场景与坐标（米） | 行人 ID |
| --- | --- | --- |
| 北侧拣货区 | 8 组货架、编号通道，中央通道沿 `x=0` 通往 `(0, 7)` | 3、4 |
| 中部门口 | 隔墙位于 `y=1.2`，中央净开口约 1.9 m。工人从墙后横穿，机器人起点为 `(0, 0)` | 1、9 |
| 东西侧通道 | 两侧门中心约为 `x=±9.575`，纵向来往于装卸区与库内 | 5、6 |
| 南侧横穿区 | `y=-2` 附近的双向人行道、斑马线和停车线 | 2、10 |
| 装卸区 | 两条滚筒打包台、托盘、货箱和 5 个编号装卸口 | 7、8 |

![仓库仿真全景](preview/overview.png)

[门口连续横穿实录（15 秒）](preview/warehouse.mp4) · [拣货区](preview/aisle.png) · [车体近景](preview/amr.png)

预览来自 Gazebo 临时相机。视频以 20 帧/秒编码，覆盖约 15.9 秒仿真时间。
检查运动间隔和速度时请使用带仿真时间戳的观测数据。

### 运行机制

- `s3_scene/warehouse.py` 用同一组静态障碍尺寸生成 Gazebo 碰撞体和 0.05 m/格的
  `warehouse.pgm`、`warehouse.yaml`，静态地图不含行人。运行文件保存在本次 ROS 启动日志目录。
- `s3_scene/vehicle.py` 给原底盘增加倒角外壳、防撞边、麦克纳姆轮外观、载物台、灯带、急停按钮和雷达。
  保留 0.8 × 0.5 m 的矩形碰撞体、PlanarMove、激光坐标和速度接口，车轮是外观件。
- `s3_scene/workers.py` 从本机 `/usr/share/gazebo-11/media/models/walk.dae`
  读取步行动画，给骨骼绑定安全帽和工鞋。各人以 0.87 至 1.24 m/s 行走。
  `src/worker.hpp` 按仿真时间更新步态和激光可见的 0.25 m 半径碰撞体。
  采用可复现的预设路线，工人不会主动避让机器人。
- 每 0.1 秒按 ID 发布同一仿真时刻的 `/s3/pedestrian_state`，跟踪节点聚合为
  一条含全部人员的 `/tracked_objects_json`。状态来自 Gazebo，包含受墙遮挡的人员。
  Nav2 障碍层仍使用真实模拟的 `/scan`。RViz 用 `/s3/markers` 显示机器人、人员位置和编号。
- `/s3/history/id_1` 到 `/s3/history/id_10` 各保留最近 100 个观测点。
  正常跨圈时 ID、轮次和历史持续保留。在仓库中，手动 `/s3/reset` 或 `/s3/start`
  会让全部工人恢复初始相位、清空旧轮次历史并立即继续行走。

### 仓库自动验收

保持机器人位于原点、朝向为零。另开终端运行以下检查，全程无需操作仿真。
如果调整了人数，请在检查命令末尾加上对应的 `--people 6` 等参数。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 run s3_pedestrian check_warehouse.py --nav2
```

2026-12-20，默认 10 人场景连续观测 31.7 秒，共 318 帧。每人至少走完一圈，逐人核对了
最近 100 个历史点。按采样时刻的碰撞体计算，人与固定障碍最小净距 0.120 m，
人与人最小净距 0.703 m。检查到与 10 个 ID 距离相符的激光回波，局部代价地图标记了门口行人。
在连续观测结束后，另行调用 `/s3/reset` 和 `/s3/start`，两次均恢复相同的 10 人初始位置，
各 ID 的历史从新轮次的首个点重新累积。另已检查 `/s3/markers` 中的车体、10 名工人和 10 个 ID。
该检查只验证当前场景和观测链路，未验证机器人动态避障。

## 保留的单人横穿基准

在 `nav2_foxy` 原有场地的北侧走廊入口，ID 1 的行人沿 X 轴从
`(-2.0, 1.9)` 走到 `(2.0, 1.9)`，与机器人从原点向北的路线交叉。
速度为 1 m/s，用时 4 秒。行人使用运动学模型和半径 0.25 m 的圆柱碰撞体。
模型生成后在起点等待，机器人保持静止即可完成 S3 验收。

### 启动与重放

在终端 A 启动场景。这个启动文件已包含 Gazebo、机器人、行人、Nav2 和 RViz2。
同一 ROS 域内无需再开原来的 bringup、fake_detection、SORT、Predictor 或 Decider。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch s3_pedestrian crossing.launch.py
```

在终端 B 触发一次横穿。再次调用 `/s3/start` 可直接从起点重放。
服务返回成功表示已排队，下一仿真步生效，暂停期间需先恢复仿真。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 service call /s3/start std_srvs/srv/Trigger "{}"
```

运行过程中可观察 Gazebo 中的橙色行人、激光回波和 RViz 的
`Pedestrian 1 history`。到达终点后轨迹保留。以下命令只让行人回到起点、停止并清空历史，
保留机器人状态和仿真时钟。

```bash
ros2 service call /s3/reset std_srvs/srv/Trigger "{}"
```

### 单人自动验收

保持机器人在原点、朝向为零，不下发导航目标。无界面运行时可在终端 A 的启动命令后添加
`gui:=false rviz:=false`。等 Nav2 启动后，在已加载工作空间的终端 B 执行

```bash
ros2 run s3_pedestrian check_crossing.py --nav2
```

脚本重置行人，连续执行两次横穿，逐点比较 Gazebo 状态、历史路径、JSON 和预期运动，
检查每帧激光朝向行人中心的测距，最后重置并检查局部代价地图。
激光检查要求每轮至少 35 帧，至少 95% 的测距与预期相差小于 5 cm。
代价地图检查使用带时间戳的 `/local_costmap/costmap_raw`，范围限于横穿区域。

要单独验证 Gazebo 两种全局重置，请先关闭原启动，在终端 A 使用

```bash
ros2 launch s3_pedestrian crossing.launch.py gui:=false nav2:=false
```

在终端 B 执行以下命令，脚本会在横穿中途分别调用 `/reset_world` 和 `/reset_simulation`。
它们影响整个 Gazebo 场景。第二个命令还会将仿真时钟归零。

```bash
ros2 run s3_pedestrian check_crossing.py --gazebo-resets
```

**日常联调使用 `/s3/reset`。** 实测全局时钟回退后，S3 历史已清空，原有
PlanarMove 的 `/odom` 和 `odom → base_link` 会暂时停更，Nav2 在此期间可能丢弃激光。
时钟追上后复测通过。如需立即重新定位，可重启整套仿真。

单元测试可在 `nav2_ws` 下运行

```bash
colcon test --packages-select s3_pedestrian --return-code-on-test-failure
colcon test-result --test-result-base build/s3_pedestrian --verbose
```

### 单人数据接口与边界

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/s3/pedestrian_state` | `s3_pedestrian/msg/PedestrianState` | 仿真时间、坐标系、ID、轮次、阶段、实测位姿、世界坐标速度和半径 |
| `/tracked_objects_json` | `std_msgs/msg/String` | 保留 GenSafeNav 所需的 `header`、`tracks[].id/x/y/timestamp`，增加 `episode` 和每人的 `vx/vy/radius` |
| `/s3/history/id_1` | `nav_msgs/msg/Path` | 每个点带观测时间，按 ID 保存本轮横穿的最近 100 点，重置后发布空路径 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 机器人雷达对实体碰撞体的测距，继续供 Nav2 障碍层使用 |

- 默认场地与 `navigation_map.yaml` 的原点和坐标轴对齐，行人状态使用 `map`。
  插件在物理更新后以 10 Hz 读取当前状态，阶段切换立即采样。
  `phase` 的 0、1、2 分别表示等待、横穿、已结束。等待和结束时仍有真实的静止行人。
- 起点、速度和距离由 Gazebo 场景控制。在线轨迹节点只接收当前观测，未来路线和未来真值不进入跟踪消息。
  验收脚本单独使用默认路线计算期望值。激光仅验证可见性，行人 ID 和位置直接来自仿真。
- 每次触发和重置都会更新 `episode`。S4 接入时应按轮次清空预测器自身缓存。
  现有 GenSafeNav 的 `predictor/predictor/human.py` 中，`set_attributes` 将时间写入了
  `past_predictions`，接入前需核对 `past_timesteps` 的使用。本阶段未改动预测器。
- S3 复用原来的地图、机器人和 DWB 配置，仅在本次启动生成的模型中将激光从 360 增至
  1080 点/圈，在两张代价地图的激光源中启用 `inf_is_valid`，并用 Foxy 的 `obstacle_range`
  使局部标记距离按原配置的 9.5 m 生效。这些设置用于清除行人离开后的残留栅格。
  有效模型和配置在本次启动日志目录的 `s3_rect_omni.sdf`、`s3_nav2.yaml`、`s3.rviz` 中。
  原 `nav2_foxy` 的启动入口仍默认加载原始模型。S3 节点不发布底盘速度。

### 单人本机验收记录

2026-12-19 在 Foxy 和 Gazebo 11.15.1 无界面仿真中完成。两次横穿均为
4.000 秒，每次 41 个带时间戳的路径点和 41 条 JSON 观测逐项匹配，激光各命中 40/40 帧。
局部代价地图在横穿时标记了入口，行人重置后检查范围内仅剩起点处的行人。
三种重置均使历史长度归零。2026-12-20 新增仓库场景后，重新验证了两次单人横穿、
激光测距、局部代价地图和 `/s3/reset`，结果一致。包内 7 项 Python 单元测试通过。
未目视验证 RViz2，未测试机器人运动中的预测或避让。
