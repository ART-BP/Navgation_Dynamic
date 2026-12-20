# S4 运动预测与不确定性估计（V2.0）

按《第一阶段_动静态混合导航系统实施指引.md》接入匀速预测、GST 与 DtACI。预测节点只订阅 S3 当前观测和仿真时钟。底盘控制仍由 Nav2 负责，未启动 GenSafeNav Decider，未修改 DWB 评分或写入代价地图。

## 启动

本机使用 Ubuntu 20.04、系统 Python 3.8、ROS 2 Foxy 和 Gazebo Classic 11。在系统终端执行。首次构建或更新消息后需要执行 `colcon build`。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to s4_prediction
source install/setup.bash
ros2 launch s4_prediction prediction.launch.py
```

默认启动 S3 十人仓库、Nav2、RViz2 和 GST + DtACI。工人连续行走，观察预测无需重置或下发导航目标。
每次只启动一套场景。在启动命令末尾按需添加参数。

| 参数 | 效果 |
| --- | --- |
| `mode:=cv` | 使用 S3 实测速度作匀速外推，误差仍由 DtACI 在线估计 |
| `mode:=gst` | 默认，历史足够时使用本机 GST 权重 |
| `mode:=off` | 仅启动 S3，关闭预测和对应 RViz 显示 |
| `scene:=crossing` | 单人横穿基准，初始静止，调用 `/s3/start` 后横穿 |
| `scene:=existing` | 仅启动预测节点，连接已运行的 S3。已有 RViz 中需手动添加 MarkerArray 订阅 `/s4/markers` |
| `people:=6` | 仓库人数，范围 1 到 10 |
| `gui:=false rviz:=false` | 无界面运行，仍启动 Nav2。只做预测联调还可加 `nav2:=false` |
| `show_step:=3` | 显示第 3 步，0 表示全部。可选 1 到 5 |
| `alpha:=0.1` | DtACI 的目标失覆盖率，范围 (0, 1) |

启动文件按当前项目目录定位 `gensafe_ws/src/GenSafeNav-ROS2/predictor`，支持 `predictor_root` 覆盖。
只为 GST 子进程调用 `~/anaconda3/envs/gensafe_ros/bin/python`，可通过 `gst_python` 更改。
使用 CPU 单线程推理。模型文件位于该 predictor 目录的 `model_weight/checkpoint/{args.pickle,epoch_100.pt}`。
若模型缺失或不兼容，预测节点启动失败，不能将缺少预测消息当作有效无人。

## RViz2

![仓库中十名行人的五个预测时刻](preview/warehouse.png)

上方图例按青、蓝、紫、橙、红标出未来 0.25、0.50、0.75、1.00、1.25 秒。
编号位置是 S3 当前观测，细线是过去轨迹，彩色点是未来中心，半透明圆盘的半径只表示该步中心预测误差。
可展开 `S4 predictions` 的 Namespaces 逐层切换。也可用以下命令只看 [0.75 秒的预测](preview/step3.png)，再恢复全部显示。
在新终端先执行 `source /opt/ros/foxy/setup.bash` 和 `source ~/gensafe_project/nav2_ws/install/setup.bash`。

```bash
ros2 param set --no-daemon --spin-time 2 /s4_predictor show_step 3
ros2 param set --no-daemon --spin-time 2 /s4_predictor show_step 0
```

## S5 可复用接口

- 输入 `/tracked_objects_json` 为 S3 的同一时刻完整观测，包含受墙遮挡的人员。ID 和位置来自 Gazebo。激光与 Nav2 障碍层独立工作。
- 输出 `/s4/predictions` 为 [PredictionFrame](msg/PredictionFrame.msg)。整帧共享原始观测时间 `header.stamp`、坐标系 `map` 和 `episode`。正常随 S3 以 10 Hz 发布。
- 每个 [PedestrianPrediction](msg/PedestrianPrediction.msg) 提供 `id`、`position`、`body_radius`、`method`、固定五个 [PredictionStep](msg/PredictionStep.msg)。每一步有 `time_from_start`、`center`、`error_radius` 和该 ID、该预测步已收到的误差样本数 `calibration_count`。单位为秒和米，时间偏移用 ROS Duration 表示。
- `/s4/markers` 为 RViz2 使用的 `visualization_msgs/msg/MarkerArray`。显示选择不改变数值预测。S5 应读取同一帧数值预测，按 `header.stamp + time_from_start` 与候选轨迹的物理时刻对齐。计算人机净距时人体半径只计一次。
- 消费端也需检查时钟、轮次和消息新鲜度，特别是预测节点未启动或异常退出时。失效时保留当前实测障碍约束。

| 状态 | 含义及数据处理 |
| --- | --- |
| 0 OK | 有效观测及预测 |
| 1 EMPTY | 上游明确发来空数组，清空历史和显示 |
| 2 TRACK_LOST | 部分 ID 不再出现，`missing_ids` 标记缺失者，仍发布其余人员。重现的 ID 重新积累历史 |
| 3 STALE | 观测与仿真时钟相差超过 0.35 秒，或持续未收到新观测。清空历史和显示 |
| 4 INVALID_INPUT | 格式错误、重复 ID、NaN、非正半径或时间戳不一致 |
| 5 FRAME_ERROR | 输入坐标系不是对齐的 map，不自动假设其他坐标系等价 |
| 6 MODEL_ERROR | 推理或误差估计异常。上述 3 到 6 均清除旧预测并发布失效状态 |

## 时间对齐与历史

1. [forecast.py](s4_core/forecast.py) 按 ID 保存 S3 已到达的时间戳和位置。根据 `GenSafeNav/crowd_nav/configs/config.py` 中的 `data.pred_timestep = 0.25`，使用观测时刻之前 1 秒内的五个等间隔位置。S3 每 0.1 秒一帧，中间时刻在两侧已到达的观测之间线性插值。历史不足时明确标为 `cv_warmup`，切换到 GST 后重新开始校准。
2. [backends.py](s4_core/backends.py) 复用原版 `CrowdNavPredInterfaceMultiEnv` 和预训练模型。保持原 ROS2 节点的 50 个输入槽、空槽默认坐标、有效掩码和均值输出。每帧批量处理已积累完整历史的人员，只发出有效 ID。单人场景也保留完整掩码。
3. 每名行人的每个预测步各有一个原版 `predictor.dt_aci.DtACI` 实例。保留原有初始半径 0.1 到 0.5 米，输出半径下限为 0。只有后续观测覆盖目标时刻才计算欧氏中心误差。比如在 2.0 秒预测 2.25 秒的位置，要等 2.3 秒观测到达，用 2.2 和 2.3 秒的位置插值，再更新该 ID 的第 1 步。在线模块不读取仿真路线或未来真值。
4. 原版 `Human.set_attributes` 会将时间写到预测队列中，且原版回调会先保存新预测再按队列索引校准。此处独立按预测发出时间和偏移匹配，保留原 GenSafeNav 工程。重复帧不重复校准。轮次变化、仿真时间回退或相邻观测间距超过 0.15 秒会清空历史和未到期预测，避免跨重置或跨缺帧评分。

## 验收

在已加载工作空间的另一个终端运行 [check_prediction.py](scripts/check_prediction.py)。
默认检查 36 个连续预测帧，核对观测、各步时间、中心、半径、校准次数及 RViz 分层。
不加 `--restart` 时只订阅。加上后会调用一次 `/s3/start`，让全部人员返回初始位置，用于核对首帧和重启后的校准时刻。
切换了显示步、人数或预测模式时，检查命令需对应指定 `--show-step`、`--people`、`--mode`。

```bash
cd ~/gensafe_project/nav2_ws
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 run s4_prediction check_prediction.py
ros2 run s4_prediction check_prediction.py --restart --frames 320
```

复测单人基准时先关闭仓库。在终端 A 启动下表中的一组配置，终端 B 运行对应检查。

| 终端 A 在启动命令后添加 | 终端 B |
| --- | --- |
| `scene:=crossing mode:=cv` | `ros2 run s4_prediction check_prediction.py --mode cv --people 1 --restart` |
| `scene:=crossing mode:=gst` | `ros2 run s4_prediction check_prediction.py --people 1 --restart` |

单元测试可单独执行。

```bash
colcon test --packages-select s3_pedestrian s4_prediction --return-code-on-test-failure
colcon test-result --test-result-base build/s4_prediction --verbose
```

### 2026-12-20 本机记录

- 单人横穿 36 帧，匀速模式的五步校准次数依次为 33、31、28、26、23。GST 的前 1 秒用于收集历史，五步对应 23、21、18、16、13。单人 GST 的 1.25 秒平均中心误差为 0.109 米（13 个已到期样本）。
- 启用 S4 时另做 S3 单人回归，连续两轮横穿均用时 4 秒，激光各命中 40/40 帧，重置后局部代价地图清除残留。
- 额外以独立测试消息验证了有效无人、单 ID 丢失、坐标系不符、NaN、观测中断和恢复。RViz2 实测含五步总览和单步切换。S4 的 8 项 Python 单元测试及 S3 的 7 项 Python 单元测试通过。
- 仓库默认 GST 模式执行 `--restart --frames 320`。共 31.9 秒仿真时间，320 帧、3,200 条人员记录、16,000 个预测步和 1,600 个 RViz 时间层核对通过。五个步长的每人校准次数分别为 307、305、302、300、297。

下表使用同一次仓库重启测试。只统计由 GST 生成且窗口内已有后续观测的样本。平均误差为预测中心和对应时刻观测位置之间的平均欧氏距离。覆盖率是该距离不超过预测发出时的误差半径的样本比例，计算不含人体半径。

| 时间偏移 | 到期样本 | 平均误差 | 实测覆盖率 |
| --- | ---: | ---: | ---: |
| 0.25 秒 | 3,070 | 0.026 m | 86.8% |
| 0.50 秒 | 3,050 | 0.080 m | 83.3% |
| 0.75 秒 | 3,020 | 0.160 m | 79.7% |
| 1.00 秒 | 3,000 | 0.262 m | 77.4% |
| 1.25 秒 | 2,970 | 0.382 m | 76.4% |

五个步长的实测覆盖率均低于 `alpha=0.1` 对应的 90% 目标。该记录仅反映这段仿真，不能当作覆盖保证。
机器人在验收中保持静止。尚未验证 S5 中机器人运动时的动态避障，预测区域也还没有经过 S6 的静态地图修正。
