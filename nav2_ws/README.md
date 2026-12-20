# nav2_ws

这是与 `gensafe_ws` 完全独立的 ROS 2 Foxy / Nav2 工作空间。

本工作空间只放置 Nav2 导航相关内容：

- Gazebo 世界和机器人模型
- 地图
- Nav2 参数
- 启动文件
- RViz 配置

这里不包含 GenSafe 节点、GenSafe 启动文件或 GenSafe 参数。

## 构建

```bash
cd /home/zezhao/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 启动完整 Nav2 仿真

```bash
ros2 launch nav2_foxy bringup.launch.py
```

默认 Gazebo 场景为约 `24 m × 18 m` 的独立导航试验场，包含外围边界、长方体障碍、圆柱障碍、L 形组合障碍和斜向 zig-zag 障碍组。首次使用时建议先通过下面的 SLAM 模式重新建图。

## 首次建图

未知环境首次运行时，先启动 SLAM 建图模式，不要启动 `bringup.launch.py`：

```bash
ros2 launch nav2_foxy mapping.launch.py
```

使用键盘或其他速度控制节点驾驶机器人探索环境。建图时 RViz 的固定坐标系为 `map`，地图话题为 `/map`，激光话题为 `/scan`。

地图完成后，在另一个终端保存：

```bash
source /opt/ros/foxy/setup.bash
source /home/zezhao/gensafe_project/nav2_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f /home/zezhao/gensafe_project/nav2_ws/src/nav2_foxy/maps/mapped_map
```

保存完成后会生成 `mapped_map.yaml` 和 `mapped_map.pgm`。使用新地图启动导航：

```bash
ros2 launch nav2_foxy bringup.launch.py \
  map:=/home/zezhao/gensafe_project/nav2_ws/src/nav2_foxy/maps/mapped_map.yaml
```

`bringup.launch.py` 会自动启动 Gazebo、机器人、Nav2 和 RViz；如果不传 `map`，会使用工作空间中的 `navigation_map.yaml` 示例地图。

Gazebo、激光雷达、里程计、TF、Nav2 和 RViz 均使用仿真时间，重新启动时应先完整关闭上一轮 Gazebo/Nav2/RViz 进程，避免多个 `/clock` 发布者造成 TF 时间跳变。

建图模式不启动 AMCL、静态地图服务器或常规 Nav2 导航，仅启动 Gazebo、机器人、SLAM 和 RViz。

也可以分开启动 Gazebo、机器人和 Nav2：

```bash
ros2 launch nav2_foxy gazebo.launch.py
ros2 launch nav2_foxy spawn_robot.launch.py
ros2 launch nav2_foxy nav2.launch.py
```

默认机器人模型和话题：

- 模型：`rect_omni`
- 速度指令：`/cmd_vel`
- 里程计：`/odom`
- 激光：`/scan`
- 坐标系：`map -> odom -> base_link`
