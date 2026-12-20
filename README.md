# GenSafeNav — ROS2 Foxy + Gazebo 11 已验证闭环部署与启动说明

版本 v1.1（闭环验证版）｜2026-12-17｜Ubuntu 20.04 x86 / ROS2 Foxy / Gazebo Classic 11

**当前验证状态：已跑通。** 用户确认：在 ROS2 Foxy 环境中启动 GenSafeNav 与 Gazebo 后，向 Decider 发送导航目标，**Gazebo 中的矩形机器人能够实际运动**。这意味着从导航目标到策略速度、控制转发、仿真运动及机器人状态反馈的基本闭环已经成立。

> 本文按**当前已经验证能运行的系统**归档，不再将 Gazebo 闭环列为“待验证”。但需明确：已验证的是**运动闭环及指令链路**，不等于已经证明矩形足迹避障安全性、真实行人感知能力或导航成功率。已取得的明确证据为“发送目标后 Gazebo 机器人移动”；文中的示例速率、话题频率和 2 m 目标均属建议检查项，不作为实测结果。


---

## 本次完成的最小闭环

```text
用户下发 /command（automatic + goal）
   ↓
GenSafeNav Decider（PPO 预训练策略）
   ↓ /gensafe/cmd_vel（Twist：vx、vy，原版 wz=0）
cmd_gate（允许执行后做限幅、超时处理）
   ↓ /sim/cmd_vel
Gazebo 11：rect_omni（矩形碰撞体、PlanarMove）
   ↓ /odom、/tf
GenSafeNav Decider（更新机器人状态）
```

**已确认：** 发送目标后 Gazebo 机器人会移动；使用 ROS2 Foxy 完成闭环，**不需要 Noetic，也不需要 `ros1_bridge`**。

**尚未实现或尚未验证：** `wz` 的算法级目标朝向控制、基于长方形 footprint 的预测碰撞安全过滤、Gazebo 物理行人与激光雷达真实感知、严格的安全性与成功率评测；本阶段使用 `fake_detection`，它不会在 Gazebo 中产生真实碰撞行人。

# 0. 先看这一页：正确的启动顺序

> **复现原则**：按 A → I 启动。正常重复运行时可以跳过终端 C 的手动运动测试；只有在 Gazebo 插件或模型更改后才做该测试。先关闭旧的静态 TF 发布器、手动 `/odom` 发布器以及所有持续发送 `/sim/cmd_vel` 的测试终端。

| 顺序 | 终端 / 环境 | 操作 | 通过标准 |
| --- | --- | --- | --- |
| A | 系统 Foxy | 启动 Gazebo 11 | /spawn_entity 和 /clock 可用 |
| B | 系统 Foxy | 生成 rect_omni.sdf | Gazebo 出现蓝色矩形 |
| C | 系统 Foxy | 手动发 /sim/cmd_vel | 前进、横移、旋转，/odom 与 TF 更新 |
| D | 系统 Foxy | 启动 cmd_gate.py（默认禁止） | /gensafe_gate 存在，enabled=False |
| E | 系统 Foxy | 启动 fake_detection | /dr_spaam_detections 有数据 |
| F | 系统 Foxy | 启动 sort_tracker | /tracked_objects_json 有数据 |
| G | Conda gensafe_ros | 启动 predictor | /predictions_json 有数据 |
| H | Conda gensafe_ros | 启动 decider（重映射） | RL model initialized；有速度发布者 |
| I | 系统 Foxy | 发送模式与目标，最后启用 gate | /sim/cmd_vel 非零，/odom 变化 |

最短故障定位：若 `/sim/cmd_vel` 没有订阅者，优先检查 Gazebo 插件；若 `/odom`、TF 正常但 `/gensafe/cmd_vel` 无输出，优先检查 GenSafeNav 输入、模式和目标；若策略有速度而机器人不动，检查 Gate 授权、超时、目标停车条件及多发布者争用。


## 0.1 日常启动速查（成功版本）

已有代码、依赖和 SDF 的情况下，**无需重新安装**。新开终端按以下次序依次启动（每个长期运行命令保持终端打开）：

| 终端 | 运行环境 | 核心命令 |
| --- | --- | --- |
| A | 系统 Foxy | `ros2 launch gazebo_ros gazebo.launch.py` |
| B | 系统 Foxy | `ros2 run gazebo_ros spawn_entity.py -entity rect_omni -file ~/gensafe_project/foxy_sim/models/rect_omni.sdf -x 0 -y 0 -z 0.05` |
| D | 系统 Foxy | `/usr/bin/python3 ~/gensafe_project/foxy_sim/scripts/cmd_gate.py` |
| E | 系统 Foxy | `ros2 run fake_detection fake_detection --ros-args -p use_sim_time:=true` |
| F | 系统 Foxy | `ros2 run sort_tracker sort_tracker --ros-args -p use_sim_time:=true` |
| G | Conda `gensafe_ros` | `python -m predictor.main --ros-args -p use_sim_time:=true -p "model_path:=$MODEL_DIR"` |
| H | Conda `gensafe_ros` | `python -m decider.main --ros-args -p use_sim_time:=true -r /cmd_vel:=/gensafe/cmd_vel` |
| I | 系统 Foxy | 发布模式与目标；确认 `/gensafe/cmd_vel` 后设置 `ros2 param set /gensafe_gate enabled true` |

**上表只列核心启动命令。** 每个终端需要事先执行第 2 节对应的 `source`；G/H 还必须配置第 6 节对应的 `PYTHONPATH`，G 还要配置 `MODEL_DIR`。新建终端不继承其他终端的 `export`。终端 C 是手动运动诊断，仅在需要排查机器人控制时运行。

**正常启动的关键观察点：** `/odom` 与 `/tf` 更新、`/tracked_objects_json` 与 `/predictions_json` 有效、Decider 打印 `RL model initialized`、发送目标后 `/gensafe/cmd_vel` 产生指令并驱动 Gazebo 机器人运动。启动成功以后，不要让旧的手动速度发布器或静态 TF 测试节点仍保持运行。


# 1. 系统架构与边界

```text
ROS2 Foxy / Ubuntu 20.04 x86

fake_detection → /dr_spaam_detections → SORT
                                    ↓
                           /tracked_objects_json
                                    ↓
                           GST + DtACI Predictor
                                    ↓
                            /predictions_json
                                    ↓
Gazebo PlanarMove → /odom + /tf → GenSafeNav Decider
                                    ↓
                            /gensafe/cmd_vel
                                    ↓
                           cmd_gate (独立保护)
                                    ↓
                               /sim/cmd_vel
                                    ↓
                           Gazebo 矩形机器人
```

> **边界**：Gazebo 运动模型接受 (vx, vy, wz)，但原版 Decider 仍输出 (vx, vy, 0)。本阶段长方体碰撞体仅用于几何仿真，尚未给强化学习策略加入矩形安全约束。

**已验证的 x86 测试架构只使用 ROS2 Foxy。** 不需要 ROS1 Noetic、`ros1_bridge` 或真实雷达；`fake_detection` 产生的行人不是 Gazebo 物理实体，不能据此测算真实碰撞率。

# 2. 已有环境与工作目录

| 项目 | 当前约定 |
| --- | --- |
| 操作系统 | Ubuntu 20.04 x86_64 |
| ROS 版本 | ROS2 Foxy（系统 apt 安装） |
| 仿真器 | Gazebo Classic 11 |
| 深度学习环境 | Conda gensafe_ros（Python 3.8） |
| ROS2 工作空间 | ~/gensafe_project/gensafe_ws |
| ROS2 源代码 | ~/gensafe_project/gensafe_ws/src/GenSafeNav-ROS2 |
| 模型文件 | ~/gensafe_project/foxy_sim/models/rect_omni.sdf |
| 速度保护 | ~/gensafe_project/foxy_sim/scripts/cmd_gate.py |

## 2.1 两种终端环境：不要混用

普通 ROS2 终端（Gazebo、fake_detection、SORT、速度保护）：

```bash
# 建议在新开的终端执行，不激活 Conda
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
which python3
# 预期: /usr/bin/python3
```

深度学习推理终端（Predictor / Decider）：

```bash
conda activate gensafe_ros
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
which python
# 预期: ~/anaconda3/envs/gensafe_ros/bin/python
```

> **注意**：Conda 的 Python 3.8 与 apt Foxy 的 rclpy 虽然主版本一致，但仍需实际 import rclpy 并初始化 ROS2。你此前已成功启动 Decider，优先沿用当前环境，不要重新安装依赖。

# 3. 一次性检查：仅初次部署或依赖缺失时执行

```bash
# 不激活 Conda；仅使用 ROS2 Foxy
source /opt/ros/foxy/setup.bash
sudo apt update
sudo apt install -y \
    ros-foxy-gazebo-ros-pkgs \
    ros-foxy-gazebo-plugins \
    ros-foxy-tf2-ros \
    ros-foxy-rviz2

gazebo --version
find /opt/ros/foxy -name libgazebo_ros_planar_move.so
ros2 pkg executables gazebo_ros
```

检查代码包是否已在工作空间：

```bash
cd ~/gensafe_project/gensafe_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 pkg list | grep -E 'fake_detection|sort_tracker|predictor|decider'
ros2 pkg executables fake_detection
ros2 pkg executables sort_tracker
```

当前工作空间与源码补丁已能运行，**不要重新 clone 覆盖或清理原工作空间**。若包可被发现，不需要重复全量 `colcon build`。建议先记录当前 Git commit、diff 和 Conda 环境以保留可复现版本。

# 4. Gazebo 阶段：创建并启动矩形全向机器人

## 4.1 模型几何与运动接口

| 参数 | 示例值 | 说明 |
| --- | --- | --- |
| 长 L | 0.80 m | X 方向长度 |
| 宽 W | 0.50 m | Y 方向宽度 |
| 高 H | 0.30 m | 底面 z=0 |
| 质量 | 30 kg | 简化运动学测试 |
| 输出 | /odom、/tf | odom → base_link |
| 输入 | /sim/cmd_vel | geometry_msgs/msg/Twist |

创建模型文件；如果此前已建 rect_omni.sdf，可先检查参数而无需覆盖：

校验 SDF：

```bash
gz sdf -k ~/gensafe_project/foxy_sim/models/rect_omni.sdf
```

## 4.2 终端 A：启动 Gazebo

```bash
source /opt/ros/foxy/setup.bash
ros2 launch gazebo_ros gazebo.launch.py
```

独立终端检查：

```bash
source /opt/ros/foxy/setup.bash
ros2 service list | grep spawn_entity
ros2 topic echo /clock
```

> **注意**：若没有 /spawn_entity，需要检查 Gazebo ROS Factory 插件是否加载；若 /clock 停止增长，检查 Gazebo 是否暂停。不要在 Gazebo 没启动成功时继续。

## 4.3 终端 B：生成模型

```bash
source /opt/ros/foxy/setup.bash
ros2 run gazebo_ros spawn_entity.py \
    -entity rect_omni \
    -file ~/gensafe_project/foxy_sim/models/rect_omni.sdf \
    -x 0 -y 0 -z 0.05
```

如果模型已存在，先删除再生成：

```bash
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \
    "{name: 'rect_omni'}"
```

## 4.4 终端 C：验证插件与手动运动

```bash
source /opt/ros/foxy/setup.bash
ros2 topic info /sim/cmd_vel -v  # Subscription count 至少 1
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

前进、横移、旋转三项分别执行（切换前 Ctrl+C，并主动发零速度）：

```bash
# 前进：
ros2 topic pub -r 10 /sim/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}}"

# 横移：
ros2 topic pub -r 10 /sim/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {y: 0.2}}"

# 旋转：
ros2 topic pub -r 10 /sim/cmd_vel geometry_msgs/msg/Twist \
    "{angular: {z: 0.3}}"

# 每次测试结束后主动停止：
ros2 topic pub --once /sim/cmd_vel geometry_msgs/msg/Twist "{}"
```

> **注意**：不要假设 PlanarMove 会自动超时停车。手动测试后必须发零速度；运行 cmd_gate 后不要再直接发布 /sim/cmd_vel，否则可能出现双发布者争用。

```bash

## 4.5 建图

```bash
source /opt/ros/foxy/setup.bash
source /home/zezhao/gensafe_project/nav2_ws/install/setup.bash

ros2 launch nav2_foxy mapping.launch.py
```

```bash
source /opt/ros/foxy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/zezhao/gensafe_project/nav2_ws/src/nav2_foxy/maps/mapped_map
```


# 5. 启动速度保护 cmd_gate（终端 D）

此处使用一个独立 ROS2 Python 节点，只承担仿真阶段的速度限幅、指令过期停车、里程计过期停车和目标附近停车；它不是碰撞避障控制器。

语法检查并运行：

```bash
/usr/bin/python3 -m py_compile \
    ~/gensafe_project/foxy_sim/scripts/cmd_gate.py
source /opt/ros/foxy/setup.bash
/usr/bin/python3 ~/gensafe_project/foxy_sim/scripts/cmd_gate.py
```

另一个终端查看：

```bash
source /opt/ros/foxy/setup.bash
ros2 param get /gensafe_gate enabled
# 预期：False；机器人暂时不能执行 GenSafeNav 指令
```

# 6. 启动算法节点（终端 E—H）

## 6.1 终端 E：fake_detection

```bash
# 普通 Foxy 终端
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
ros2 run fake_detection fake_detection --ros-args -p use_sim_time:=true
```

检查：

```bash
ros2 topic hz /dr_spaam_detections
```

## 6.2 终端 F：SORT

```bash
# 普通 Foxy 终端
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
ros2 run sort_tracker sort_tracker --ros-args -p use_sim_time:=true
```

检查：

```bash
ros2 topic hz /tracked_objects_json
```

> **注意**：SORT 源码在没有任何下游订阅者时会跳过处理，因此在 Predictor 尚未启动时，/tracked_objects_json 可能暂时没有输出。先让 Predictor 订阅，再看数据是否持续更新。

## 6.3 终端 G：Predictor（GST + DtACI）

```bash
conda activate gensafe_ros
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
export PYTHONPATH="$HOME/gensafe_project/gensafe_ws/src/GenSafeNav-ROS2/predictor${PYTHONPATH:+:$PYTHONPATH}"
export MODEL_DIR="$HOME/gensafe_project/gensafe_ws/src/GenSafeNav-ROS2/predictor/model_weight"
ls -lh "$MODEL_DIR/checkpoint"
python -m predictor.main --ros-args \
    -p use_sim_time:=true \
    -p "model_path:=$MODEL_DIR"
```

启动后另开普通 Foxy 终端验证：

```bash
source /opt/ros/foxy/setup.bash
ros2 topic hz /tracked_objects_json
ros2 topic hz /predictions_json
ros2 topic echo /predictions_json std_msgs/msg/String
```

> **注意**：官方 Predictor 读取 model_weight/checkpoint/args.pickle 和匹配的 epoch_*.pt；model_path 参数应指向 model_weight，而不是单个 .pt 文件。

## 6.4 终端 H：Decider（PPO Policy）

```bash
conda activate gensafe_ros
source /opt/ros/foxy/setup.bash
source ~/gensafe_project/gensafe_ws/install/setup.bash
export PYTHONPATH="$HOME/gensafe_project/gensafe_ws/src/GenSafeNav-ROS2/decider${PYTHONPATH:+:$PYTHONPATH}"
python -m decider.main --ros-args \
    -p use_sim_time:=true \
    -r /cmd_vel:=/gensafe/cmd_vel
```

验收日志：RL model initialized. 这仅表示策略已初始化、权重已加载，不代表已有速度输出。

# 7. 发送目标并运行闭环（终端 I）

先检查数据、确认已经没有旧的固定 TF 或手动 /odom 发布器：

```bash
source /opt/ros/foxy/setup.bash
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic hz /tracked_objects_json
ros2 topic hz /predictions_json
ros2 topic info /gensafe/cmd_vel -v
```

设置自动模式和目标：

```bash
ros2 topic pub --once /command std_msgs/msg/String \
    "{data: 'mode:automatic'}"
ros2 topic pub --once /command std_msgs/msg/String \
    "{data: 'auto:goal:2.0,0.0'}"
```

确认 Decider 已持续输出速度：

```bash
ros2 topic echo /gensafe/cmd_vel geometry_msgs/msg/Twist
ros2 topic hz /gensafe/cmd_vel
```

只有确认输出正常后，才启用控制。**务必同步 Gate 的目标参数**：Gate 默认检查的是 `(2.0, 0.0)`，若发送了别的目标，应先同步对应 `goal_x` 和 `goal_y`，否则可能提前停车或到点不停车：

```bash
# 若本次目标为 (2.0, 0.0)，保持如下配置
ros2 param set /gensafe_gate goal_x 5.0
ros2 param set /gensafe_gate goal_y 0.0
ros2 param set /gensafe_gate goal_tolerance 0.3

# 再授权执行
ros2 param set /gensafe_gate enabled true
ros2 topic echo /sim/cmd_vel geometry_msgs/msg/Twist
ros2 topic echo /odom nav_msgs/msg/Odometry
```

停止：

```bash
ros2 param set /gensafe_gate enabled false
ros2 topic pub --once /command std_msgs/msg/String \
    "{data: 'stop'}"
```

> **注意**：发送 `mode:automatic` 会重置 RL 状态和目标，因此一定要先切换模式，再发送 `auto:goal`。当前 `fake_detection` 在算法内部产生行人，但 Gazebo 中没有这些行人的碰撞体。

**本次已验证的现象：** 完成以上启动和目标发布后，Gazebo 中的矩形机器人实际运动。这是本版文档的核心验收结果；重新安装、迁移或修改代码后，应重复以上验证。

# 8. 关键话题对照表

| 话题 | 类型 / 坐标系 | 发布者 → 订阅者 | 检查方法 |
| --- | --- | --- | --- |
| /clock | rosgraph_msgs/Clock | Gazebo → 所有仿真时间节点 | ros2 topic echo /clock |
| /odom | nav_msgs/Odometry；odom | Gazebo → Decider、Gate | ros2 topic hz /odom |
| /tf | tf2_msgs/TFMessage | Gazebo → Decider | tf2_echo odom base_link |
| /dr_spaam_detections | geometry_msgs/PoseArray | fake_detection → SORT | ros2 topic hz |
| /tracked_objects_json | std_msgs/String (JSON) | SORT → Predictor、Decider | ros2 topic echo |
| /predictions_json | std_msgs/String (JSON) | Predictor → Decider | ros2 topic hz |
| /command | std_msgs/String | 终端 → Decider | ros2 topic info -v |
| /gensafe/cmd_vel | geometry_msgs/Twist | Decider → Gate | ros2 topic echo |
| /sim/cmd_vel | geometry_msgs/Twist | Gate → Gazebo 插件 | ros2 topic info -v |


# 11. 实验阶段与验收记录

| 阶段 | 当前状态 | 证据 / 判断 |
| --- | --- | --- |
| CrowdNav 原版算法可视化 | ✅ 已完成 | 已运行 `test.py` / 可视化 |
| fake_detection、SORT | ✅ 已接入当前运行链 | 向 Predictor / Decider 提供模拟人群状态；重启时可用话题检查 |
| GST + DtACI Predictor | ✅ 已接入当前闭环运行链 | 原版决策链路建立；如异常可查 `/predictions_json` |
| Decider PPO 权重初始化 | ✅ 已完成 | 出现 `RL model initialized` |
| Gazebo 矩形机器人生成与运动 | ✅ 已完成 | 用户确认 Gazebo 中机器人实际移动 |
| 导航目标 → PPO → Gate → Gazebo | ✅ **闭环已调通** | 用户确认发送目标后 Gazebo 机器人运动 |
| ROS2 Foxy 单栈、无需 Bridge | ✅ 已采用 | 仿真、算法和控制统一在 Foxy 下 |
| 原版网络直接输出 `wz` | ❌ 未实现 | 当前原版输出 `(vx, vy, 0)`；Gazebo 可执行 `wz` 不代表 PPO 生成 `wz` |
| 矩形 footprint 预测碰撞过滤 | ⏳ 待开发 | 当前只有 Gazebo 矩形碰撞体，策略仍是圆形近似 |
| 真实人群碰撞评测与激光 DR-SPAAM | ⏳ 待开发 | 当前 `fake_detection` 不提供 Gazebo 物理行人 |

建议保存本次**成功闭环**的复现实验记录：Gazebo 运动截图或短视频、`ros2 node list`、`ros2 topic hz /odom`、`ros2 topic hz /predictions_json`、`ros2 topic hz /gensafe/cmd_vel`，以及运行时 CPU/GPU 占用。后续论文实验可以此作为基础系统基线，但需单独补充碰撞率、安全距离和成功率测量。
