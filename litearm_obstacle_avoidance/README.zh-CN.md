[English](README.md) | 简体中文

# litearm_obstacle_avoidance

`litearm_obstacle_avoidance` 是 litearm 七轴机械臂的避障功能包，由原
`litearm_d435i_perception` 和 `litearm_obstacle_avoidance` 合并而来。它覆盖：

- 机械臂 + LiteGrip 夹爪的组合描述、SRDF 与夹爪包络；
- 假硬件干跑栈、Gazebo Classic 物理仿真、静态场景与验收探针；
- Gazebo 中的固定外置 D435i 感知，以及腕装相机多视角扫描；
- 真机眼在手外 D435i 避障：手眼标定 TF、3cm 包络 / 飞点过滤、supervisor
  停-重规划；
- RViz 6-DOF 目标 marker 与命令行目标工具。

规划参数（运动学、关节限位、OMPL 流水线）来自 `litearm_moveit_config`。
以下命令都在工作区根目录 `~/litearm_ws` 下执行。

## 环境要求

| 项目 | 要求 |
| --- | --- |
| 系统 | Ubuntu 22.04 (jammy)，x86_64 |
| ROS 2 | Humble Hawksbill |
| 工作区内的包 | `litearm_moveit_config`、`litearm_ros2_control`、`litearm_description`、`litegrip_description`、`litearm-cpp` |
| 机械臂 | 干跑栈和仿真不需要；真机避障需要直连 USB 的 LiteArm |
| 显示 | 可选；RViz 需要，探针不需要 |
| Gazebo | Classic 与 `gazebo_ros2_control`，仅 `obstacle_gazebo` / `d435i_*` 需要 |
| 相机 | 真机避障需要 `realsense2_camera`；仿真相机用 `gazebo_plugins` |

## 1. 编译工作区

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**不要**加 `--symlink-install`。工作区通过 `EXCLUDE_FROM_ALL` 把 `litearm-cpp`
SDK 引入 `litearm_ros2_control`，SDK 的 CLI 可执行文件因此不会被编译，但它的
安装规则仍然执行；符号链接安装随后会报
`ament_cmake_symlink_install_targets() can't find`。普通 `colcon build` 会编译
工作区内的全部包。

## 2. 运行干跑栈

```bash
ros2 launch litearm_obstacle_avoidance obstacle_fake.launch.py
```

这条命令启动假硬件控制栈、MoveIt、静态场景和 RViz。等到日志出现
`Configured and activated joint_trajectory_controller` 后再下发目标：action
server 要等 spawner 激活控制器后才存在。

在 RViz 里用 **MotionPlanning** 面板设置目标，然后规划或执行。无显示环境可以加
`use_rviz:=false`，再用探针驱动这套栈：

```bash
ros2 launch litearm_obstacle_avoidance obstacle_fake.launch.py use_rviz:=false
```

另开一个终端：

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
python3 "$(ros2 pkg prefix litearm_moveit_config)/lib/litearm_moveit_config/moveit_probe.py" --execute
```

`obstacle_fake.launch.py` 支持的参数：

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `use_rviz` | `true` | 启动带 MoveIt 布局的 RViz |
| `use_synthetic_cloud` | `false` | 发布 `/synthetic_cloud` 并启用 Octomap |
| `scene_file` | `config/scene.yaml` | 静态工位；传 `''` 不加载任何世界物体 |
| `start_supervisor` | `false` | 启动 `avoid_supervisor.py` |
| `gripper_envelope_margin` | `0.01` | 手指包络额外外扩量，单位米 |
| `ros_domain_id` | `42` | 所有节点使用的 ROS domain |
| `ros_localhost_only` | `true` | 只在本机发现 |

## 3. 运行 Gazebo 避障仿真

```bash
ros2 launch litearm_obstacle_avoidance obstacle_gazebo.launch.py
```

无显示环境：

```bash
ros2 launch litearm_obstacle_avoidance obstacle_gazebo.launch.py \
    gui:=false use_rviz:=false start_supervisor:=true
```

Gazebo 栈把 `mock_components` 换成 Gazebo Classic 物理引擎。控制器名称、JTC
action 与探针接口都保持不变，因此包内的探针可以直接复用它。

`worlds/obstacle_avoidance.world` 里的世界几何必须与 `config/scene.yaml`
一致。在一个文件里改了夹具位姿，就要同步改另一个；否则 Gazebo 与 MoveIt 对
障碍物位置的判断会不一致。

## 4. D435i Gazebo 感知避障

### 数据链路

```text
Gazebo depth camera (libgazebo_ros_camera.so)
  -> /camera/depth/color/points        (frame_id=camera_depth_optical_frame)
  -> PointCloudOctomapUpdater          (config/sensors_3d_gazebo.yaml)
     · ShapeMask 自滤波：排除落在机器人碰撞体内部的点
     · padding_offset 外扩，降低“擦边”规划
  -> Octomap (frame_id=base_link)
  -> /monitored_planning_scene
  -> OMPL 碰撞检查 / d435i_supervisor 剩余轨迹复检
```

话题名刻意对齐真实 `realsense2_camera`：

| 话题 | 内容 |
| --- | --- |
| `/camera/depth/color/points` | 深度点云（MoveIt 消费） |
| `/camera/depth/color/depth/image_raw` | 深度图 float32（仿真侧插件附带） |
| `/camera/color/image_raw` | 彩色图 |
| `/camera/color/camera_info` | 彩色相机内参 |

`libgazebo_ros_camera.so` 来自 `ros-humble-gazebo-plugins`；没装时 Gazebo 不会
出点云，`d435i_supervisor` 会以 `no_sensor/no_octomap` 拒绝运动。

### 启动

有显示环境：

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py
```

无显示（验收/服务器）：

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  gui:=false use_rviz:=false
```

默认 `ROS_DOMAIN_ID=42`、`ROS_LOCALHOST_ONLY=1`。**每个新终端**（运行
`ros2 topic`、`ros2 run`、RViz 等）都要先执行：

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
```

否则终端和仿真不在同一个 ROS 域，会表现为
`Waiting for at least 1 matching subscription(s)...` 一直等待，或
`✗ 没有节点订阅 /movable_block/target_pose`——节点其实在跑，只是互相看不见。

关键 launch 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `gui` | `true` | 启动 gzclient |
| `use_rviz` | `true` | 启动 RViz2（含点云、图像、Octomap 场景） |
| `scene_file` | 空 | 可选加载 `config/scene.yaml` 静态碰撞对象；默认只用相机 Octomap |
| `camera_mount_file` | `config/camera_mount.yaml` | 相机安装位姿（Gazebo 与 TF 共用） |
| `start_camera` | `true` | 插入 Gazebo D435i；接真机/外部相机时设 `false` |
| `sensor_heartbeat_topic` | `/camera/color/camera_info` | supervisor 判传感器存活用的小消息话题 |
| `start_movable_block` | `true` | 插入可实时改位的演示物块 |
| `movable_block_pose` | `0.30 0.55 -0.06` | 物块初始位置 `x y z`（m，world/base_link） |
| `movable_block_yaw` | `0.0` | 物块初始绕 Z 轴朝向（rad） |
| `start_dynamic_obstacle` | `false` | 默认不插入动态障碍；`true` 才插入并驱动 `dynamic_obstacle` |
| `dynamic_mode` | `sweep` | `sweep` 往复；`once` 走一遍就停 |
| `dynamic_speed` | `0.20` | m/s |
| `extra_gazebo_args` | 空 | 追加给 gzserver，例如 `--verbose` |

### 性能

这套栈在集显 + 桌面后台较重时容易卡。实测（i5-14450HX、集显，同时开着
VSCode/Firefox）：

| 配置 | 主要 CPU | RTF |
| --- | --- | --- |
| 640×480/15 Hz、subsample=2、Octomap 5 Hz、GUI+RViz | move_group 65–99%、rviz2 53%、gzserver 34%、gzclient 15% | 0.745 |
| 当前默认（424×240、深度 10 Hz/彩色 5 Hz、subsample=2、Octomap 10 Hz/0.02 m、RViz 15 FPS） | 明显下降 | 接近 1.0 |

瓶颈不是规划器本身，而是：

- `PointCloudOctomapUpdater` 的 **ShapeMask 自滤波**：每个点都要对机器人
  碰撞体做包含判断，点云越密、更新越频繁，`move_group` 越吃 CPU；
- **RViz + Gazebo GUI** 的场景/点云/图像渲染共用集显；
- supervisor 之前为了判断传感器存活，订阅并反序列化了整份 `PointCloud2`
  （Python 每帧几百 KB）；现在改订阅 CameraInfo 心跳。真机 launch 同时
  订阅深度和彩色两路（`sensor_topics`），任一停发都会拒绝运动。

如果仍然卡，按顺序试：

1. **只留一个界面**：`gui:=false use_rviz:=true`，或
   `gui:=false use_rviz:=false` 看纯仿真。
2. 在 RViz Displays 里关掉「相机彩色图」；「相机点云」默认已关闭，需要看
   原始点云时再打开（Octomap 在 MotionPlanning 的 Scene Geometry 里）。
3. 继续降 `models/d435i_camera.sdf` 的分辨率/帧率，或把
   `config/sensors_3d_gazebo.yaml` 的 `point_subsample` 提到 4，或把
   `octomap_resolution` 调到 0.03。**不要**把 `max_update_rate` 降到 5 Hz
   以下：手臂在动，点云和自滤波的机器人位姿有时间差，更新太慢会把旧手臂点
   留成幽灵障碍，supervisor 会反复重规划。10 Hz（与深度相机同频）是默认值。
4. 用 `top` 和 `gz stats` 区分：`gzserver` 高 = 相机渲染/物理；`move_group`
   高 = 点云/Octomap；`rviz2` 高 = 显示内容。

### 验收

```bash
ros2 run litearm_obstacle_avoidance acceptance_d435i.sh
```

或分步：

```bash
# 终端 1：起栈（无显示）
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  gui:=false use_rviz:=false

# 终端 2：先进入与终端 1 相同的 ROS 域
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

ros2 run litearm_obstacle_avoidance d435i_probe.py
```

`d435i_probe.py` 依次检查：

1. 相机点云在发，`/monitored_planning_scene` 出现非空 Octomap，
   supervisor 确认 `octomap_seen=true`；
2. 回到 `ready`，再用 `/compute_fk` 把一个已知可达关节位形换算成
   `ee_link` 位姿，作为 `PoseStamped` 目标；经 `/compute_ik` + OMPL
   规划并执行，位置误差 < 5 cm、姿态误差 < 0.2 rad；
3. 回 `ready`；
4. 再发位姿目标；从 supervisor 刚发布的轨迹中取中点附近（50%）的
   `ee_link` 位姿，把 Gazebo 里的 `dynamic_obstacle` 直接移到那里
   （相机能看到，Octomap 会更新）；
5. 期望 supervisor 复检剩余轨迹 → 取消 → 重规划，`replans >= 1`，
   最终仍 `succeeded`。

第 4 步是刻意的**确定性注入**：固定往复 sweep 不一定真的穿过当前规划
路径，验收需要可重复触发。**动态障碍默认关闭**，所以默认跑验收时第 4/5
步会自动跳过，只覆盖“感知 + 静态位姿”；要看动态重规划，用
`start_dynamic_obstacle:=true` 启动。

### 可移动物块（默认开启）

启动后工位外的地面上有一个橙红色物块。它只有 visual、没有 collision，
`<static>true</static>`，由 `movable_block.py` 通过
`/gazebo/set_entity_state` 改世界位姿；移动后 D435i 立刻在新位置看到它，
`/camera/depth/color/points`、Octomap 和 `/monitored_planning_scene` 实时更新。

无 GUI（`gui:=false`）时也可以改位置。另开终端，先进入同一个 ROS 域，再执行：

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

# 摆到工作台上方（world 与 base_link 在本仿真中重合）
ros2 run litearm_obstacle_avoidance move_block.py 0.25 0.10 0.20

# 只改位置、顺带绕 Z 轴转 45 度
ros2 run litearm_obstacle_avoidance move_block.py 0.25 0.10 0.20 --yaw 0.785

# 回初始停车位
ros2 run litearm_obstacle_avoidance move_block.py --reset
```

也可以直接用 ROS 接口输入（`PoseStamped` 的 `header.frame_id` 接受
`world` 或 `base_link`）：

```bash
ros2 topic pub --once /movable_block/target_point \
  geometry_msgs/msg/Point "{x: 0.25, y: 0.10, z: 0.20}"

ros2 topic pub --once /movable_block/target_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 0.25, y: 0.10, z: 0.20}, orientation: {w: 1.0}}}"

ros2 service call /movable_block/reset std_srvs/srv/Trigger
```

物块出现在 Octomap 后会被 MoveIt 当成障碍物，规划会自动绕开。

### 动态障碍演示（默认关闭）

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  start_dynamic_obstacle:=true dynamic_mode:=sweep
```

方块先停在 park，不会自己动；再手动使能：

```bash
ros2 service call /dynamic_obstacle/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /dynamic_obstacle/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /dynamic_obstacle/reset std_srvs/srv/Trigger
```

固定 sweep 不一定穿过当前规划路径；要现场看重规划，可在机械臂执行中发一个会
穿过 sweep 的位姿目标，或直接用 `d435i_probe.py` 的确定性注入。

## 5. 真机 D435i 避障

```bash
ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py
```

默认启动直连 USB 控制栈、move_group、D435i、标定 TF、supervisor、目标
marker、包络/飞点过滤和 RViz。机械臂模型不含夹爪。launch 不启动 Gazebo，
也不使用仿真时间。

控制栈已经在别处运行时加 `start_control:=false`；相机驱动在别处运行时加
`start_camera:=false`；只看感知时加 `start_supervisor:=false`。

### 手眼标定

真机栈使用眼在手外的 D435i 标定。`config/handeye/` 里可能留有之前几次的
标定文件，它们都只是**某一台相机、某一个安装位置**的参考测量，不是通用
标定。

**包里的标定不能直接信。** 手眼变换是相机和机器人基座之间的物理测量。
换机器人、换相机、换安装位置，相机被移动或碰过，或者机器人基座被挪过，
存下来的文件就失效。需要重新标定，再做验证，然后才能驱动机械臂。

重新标定：

1. 相机刚性固定，标定后不要移动。移动相机或机器人基座都会让结果失效。
2. 用 6x6 ChArUco 板（方格 30 mm、标记 22.5 mm）刚性固定在机器人法兰上，
   采集至少 16 个眼在手外位姿。使用 1280x720 彩色图像，记录每个位姿的
   `T_base_flange`。
3. 从 `/camera/color/camera_info` 读取实际的 D435i 彩色内参。1280x720 下
   彩色 `fx` 约为 910，不是 615。在 HandEye Studio 里用彩色内参跑眼在手外
   TSAI 或 PARK，检查重投影误差和残差，保存结果。
4. 保持约定：`T_base_cam` 把相机坐标系变换到 `base_link`。相机坐标系是
   彩色光学帧（x 右、y 下、z 前）。`camera_calibration_tf.py` 会把它和驱动
   发布的 `camera_link -> camera_color_optical_frame` 出厂变换复合，然后
   发布 `base_link -> camera_link`。
5. 把新文件传给 launch：

   ```bash
   ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py \
     calibration_file:=$HOME/litearm_ws/handeye.json
   ```

   除非标定板是通过深度/IR 流观测的，否则保持
   `calibration_frame:=camera_color_optical_frame`。接了多台 RealSense 时
   用 `camera_serial:=...` 指定。

验证标定：

1. 启动栈并打开 RViz：

   ```bash
   ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py \
     start_supervisor:=false
   ```

2. 打开原始点云，和机器人模型对比。手臂和底座必须重合；差几厘米就是
   标定缺陷。
3. 检查 `/camera/depth/color/points_filtered`。手臂表面应该被滤掉；如果
   还有手臂点，说明自滤波或外参有问题。
4. 看 MotionPlanning > Scene Geometry。Octomap 不能长到手臂、底座或
   台面接触区域上。如果出现，垫高底座或裁掉台面那一块。
5. 在急停可触达的情况下先发一个小目标，确认后再做大幅度运动。

### 真机 launch 参数

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `start_control` | `true` | 启动直连 USB 控制栈 |
| `start_camera` | `true` | 启动 `realsense2_camera_node` |
| `camera_serial` | 空 | 按序列号选择 RealSense |
| `start_supervisor` | `true` | 规划、执行并复检剩余轨迹 |
| `start_goal_marker` | `true` | 启动 RViz 6-DOF 目标 marker |
| `retreat_enabled` | `false` | 重规划预算用完后原地停；`true` 则退回 ready |
| `max_replans` | `20` | 被挡恢复次数；每次恢复开始执行后归零 |
| `max_no_path_retries` | `3` | 连续多少次返回空轨迹才判定“无路径” |
| `replan_budget_reset_on_success` | `true` | `false` = 每个目标硬上限 `max_replans` |
| `velocity_scaling` | `0.08` | supervisor 速度；首轮保持 0.05 到 0.1 |
| `calibration_file` | 包内的手眼 JSON | 手眼标定 JSON；换成你自己的标定结果 |
| `calibration_frame` | `camera_color_optical_frame` | 手眼 JSON 对应的相机帧 |
| `shape_tf_cache_wait` | `0.5` | ShapeMask 查 TF 的等待时间（秒） |
| `allow_move_group_execution` | `false` | 是否允许 move_group/RViz Execute 直接执行；真机默认只走 supervisor |
| `start_cloud_envelope_filter` | `true` | 启动 3cm 机器人包络 / 飞点过滤节点 |
| `cloud_envelope_padding` | `0.03` | 包络过滤的总 padding；0.03 = 2cm 内置 + 1cm 额外 |
| `cloud_envelope_enabled` | `false` | 启动时是否已开启；运行时在 RViz 点击标记切换 |
| `scene_file` | 空 | 可选的静态场景 YAML |
| `ros_domain_id` | `42` | 所有节点使用的 ROS 域 |
| `ros_localhost_only` | `true` | 只在本机发现 |

真机 launch 默认把传感器心跳设为深度和彩色两路 CameraInfo
（`sensor_topics`），`max_state_age=0.3`、`max_sensor_age=0.5`、
`max_octomap_age=1.5`；任一数据源或 Octomap 过期都会拒绝运动。规划显式
使用当前关节值，并拒绝被 `FixStartStateCollision` 挪动过的起点；执行中
实际跟踪误差超过 `max_tracking_error=0.1` rad 直接 `safe_stop`。
如果现场出现 `stale_octomap` 误报，先看 `/d435i_supervisor/status` 里的
`octomap_age` 和 `/monitored_planning_scene` 的实际频率，再调整
`max_octomap_age`；设为 0 可关闭该检查。
`allow_move_group_execution=false` 时 RViz Execute 和
`moveit_probe.py --execute` 都不能绕过 supervisor；需要手动调试时显式
加 `allow_move_group_execution:=true`。

### 包络过滤与飞点过滤

真机 launch 直接启动本包的 C++ 节点 `cloud_envelope_filter`（不再由
`litearm_moveit.launch.py` 跨包启动）。它把原始
`/camera/depth/color/points` 变成 `/camera/depth/color/points_envelope`
再给 Octomap。

它始终执行飞点过滤：用 `/camera/depth/camera_info` 把每个点投回像素平面，
邻域深度跨度超过 `flying_pixel_depth_jump`（默认 0.03 m，半径 1 px）的像素
直接丢弃，专门去掉 D435i 在机械臂轮廓和桌面之间产生的“中间深度扇面”——
也就是 2 cm 自滤波删不掉、最后变成台阶状幽灵体素的那一层。点云不需要是
有序点云。

在 RViz 的 `/cloud_envelope_filter` 交互标记里点击绿色/灰色小球，还可以
额外切换“机器人碰撞模型周围 3cm”包络（内置 2cm + 额外 1cm）。绿色开、
灰色关；这是模型包络，不是手动框选线缆；线缆离模型超过 3cm 时需要
cable_guard 或手动区域过滤。关掉 `start_cloud_envelope_filter` 时，要同时
把 `config/sensors_3d_real.yaml` 的 `point_cloud_topic` 改回
`/camera/depth/color/points`。

传感器调参在 `config/sensors_3d_real.yaml`。`padding_offset` 是自滤波的
膨胀量，不是规划安全裕度。外参准确时首轮 `0.02` m 可用；手臂表面漏进
Octomap 时提到 `0.03`。规划裕度靠 `octomap_resolution`、静态场景和低速。

### supervisor

`d435i_supervisor.py` 在场景更新后规划、执行并复检剩余轨迹。被挡住的点会
取消 JTC 目标，从当前状态重规划。两个预算决定什么时候放弃：`max_replans`
（20）统计“被挡恢复”的次数，每次恢复的轨迹开始执行后归零，所以它限制的是
**连续恢复失败**，而不是整趟任务的总次数；`max_no_path_retries`（3）统计
连续返回空轨迹的次数，只有它才会以“无路径”结束重规划。要按目标做硬上限，
设 `replan_budget_reset_on_success:=false`。默认 `retreat_enabled=false`，
放弃时原地 `safe_stop`；加 `retreat_enabled:=true` 则以 0.05 缩放退回 ready。
`ignore_base_link_contacts` 只忽略底座与场景对象（台面/安装板）的固定接触；
`base_link` 与其他机器人 link（如 `base_link` ↔ `ee_link`）的接触仍会检查。
安全停会先取消 JTC 目标并保持 busy，直到关节速度降到
`stop_velocity_tolerance` 以下或 `stop_wait_timeout` 到期，避免用还在运动
的状态规划新目标。

### 目标 marker 和命令行工具

RViz marker 放在当前 `ee_link`。拖动蓝色方块平移，拖动 x/y/z 三个圆环
旋转。拖动时节点以 10 Hz 求 IK，并把一条幽灵臂发到
`/display_planned_path`；幽灵臂只是预览，不会动机器人。右键 marker 菜单：

- Send goal：把位姿发到 `/d435i_supervisor/goal_pose`；
- Home：把七个关节的零位发到 `/d435i_supervisor/goal_joints`；
- Preview：只做 IK 和 OMPL，把轨迹发出来但不执行；
- Reset：把 marker 放回当前 `ee_link`；
- Cancel：调用 `/d435i_supervisor/cancel`。

Home 菜单发送的是零位。想回 ready，把 launch 里的 `home_positions` 改成
`[0.0, 0.0, 0.0, -1.5708, 0.0, 0.0, 0.0]`。

命令行工具打印当前位姿和关节角，也可以发位姿、关节目标或零位：

```bash
ros2 run litearm_obstacle_avoidance goal_tool.py
ros2 run litearm_obstacle_avoidance goal_tool.py --home
ros2 run litearm_obstacle_avoidance goal_tool.py \
  --pose 0.25 0.0 0.25 3.14159 0.0 0.0
ros2 run litearm_obstacle_avoidance goal_tool.py \
  --joints 0 0 0 -1.5708 0 0 0
```

## 6. 腕装相机多视角扫描（可选）

固定外置相机 launch 仍然保留。腕装扫描是另一个 launch，两者都会发
`/camera/...`，不要同时启动：

```bash
# 有显示
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py

# 无显示
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py \
  gui:=false use_rviz:=false

# 只做 IK/可达性检查，不动机械臂
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py \
  gui:=false use_rviz:=false scan_dry_run:=true
```

相机是挂在 `ee_link` 上的固定机器人 link（`config/wrist_camera.xacro`），
`robot_state_publisher` 会发布 `base_link -> ... -> camera_link ->
camera_*_optical_frame` 的动态 TF。默认是**侧视**安装：
`camera_mount_xyz="0 0.075 0.02"`、`camera_mount_rpy="0 0 0"`
（相机 +X = ee_link +X）。把光轴装成工具轴方向（rpy `0 -pi/2 0`）会让
顶视/环视的朝下位形在本臂上不可达——实测顶视和 55° 位置 KDL 全种子无解。
改安装位姿后先用 `scan_dry_run:=true` 验证。

`wrist_scan.py` 生成顶视 + 55° 环视（默认 8 个方位角），可选 30° 前侧
低环；用多组种子解 IK 并逐个校验状态；**顶视优先、低环最后**；每个环视
先到上方 8 cm 的预视角，再短距离下降；每段用 OMPL 规划、JTC 执行；每个
视角停稳 dwell 秒，让 `PointCloudOctomapUpdater` 把点云融进同一张
`base_link` Octomap。跨工位转移加 `ee_link` 最低高度路径约束
（`scan_safe_transfer_z`，默认 0.30 m）；约束规划失败会回退无约束并打
warning。覆盖率统计用 `/camera/depth/color/points_filtered`。

launch 用 `config/sensors_3d_wrist.yaml` 把**两台深度相机融进同一张
Octomap**：固定外置 D435i 用 `/fixed_camera/depth/color/points` 和
`fixed_camera_*` 帧，腕装 D435i 用 `/camera/...`。固定相机连续看整个
工作台，腕装相机补遮挡和近场细节。默认不再预置已知静态工位，桌子/夹具
由这两台相机观测；需要额外已知场景时可传 `scene_file:=...`。

执行期间扫描节点还监听 `/monitored_planning_scene`：地图或碰撞对象更新时，
对**剩余轨迹点**调用 `/check_state_validity` 复检（用 `scan_check_period`
限频，从 `scan_check_lookahead` 之后开始采样）。发现被挡就取消 JTC goal、
等 `scan_cancel_settle` 停稳，再从当前状态重规划，单段最多
`scan_max_exec_replans` 次。每条规划轨迹都会发布到
`/wrist_scan/planned_trajectory`。这是“停-重规划”，不是 MoveIt Servo。

确定性验证：

```bash
ros2 run litearm_obstacle_avoidance wrist_runtime_probe.py
```

它等待 `/wrist_scan/planned_trajectory`，在第一条足够长的轨迹中点注入
6 cm 方块，期望 `runtime_replans >= 1`，结束后移除方块。退出码 0 表示
复检触发；2 表示没有触发。

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `scan_targets` | `0.10,0.0,0.10` | 注视点，分号分隔 |
| `scan_radius` | `0.40` | 相机到注视点距离（m） |
| `scan_elevations` | `90,55` | 仰角（deg）；加 `30` 得到低环 |
| `scan_azimuths` | `8` | 每圈方位角数量 |
| `scan_dwell` | `0.60` | 每视角停稳采集秒数 |
| `scan_coverage_target` | `0.90` | 达到后提前结束（实测约 40–57%，默认会跑完整图案） |
| `scan_max_views` | `0` | 最多执行视角数（0=全部） |
| `scan_clear_octomap` | `false` | 扫描前清空地图；false 保留启动期间建好的地图 |
| `scan_top_first` | `true` | 顶视优先，按仰角从高到低，低环最后 |
| `scan_safe_transfer` | `true` | 每个环视从上方 8 cm 预视角接近；跨工位转移加最低高度约束 |
| `scan_safe_transfer_z` | `0.30` | 转移时 `ee_link` 最低高度（m） |
| `scan_approach_height` | `0.08` | 预视角相对目标视角的抬升高度（m） |
| `scan_runtime_check` | `true` | 场景更新时复检剩余轨迹 |
| `scan_check_period` | `0.50` | 复检限频（s） |
| `scan_check_lookahead` | `0.40` | 跳过已承诺路径的时间（s） |
| `scan_check_stride` | `2` | 剩余轨迹采样步长（轨迹点） |
| `scan_max_exec_replans` | `3` | 单段轨迹被挡时最多重规划次数 |
| `scan_cancel_settle` | `0.50` | 取消 JTC goal 后等待停稳（s） |
| `scene_file` | 空 | 可选已知静态场景；空 = 只用两台相机 |
| `start_fixed_camera` | `true` | 启动固定外置 D435i，与腕装相机喂同一张 Octomap |
| `fixed_camera_mount_file` | `config/fixed_camera_mount.yaml` | 固定相机安装位姿/帧名 |
| `scan_roi_min` / `scan_roi_max` | `-0.40,-0.50,-0.05` / `0.60,0.50,0.45` | 覆盖率 ROI |
| `scan_dry_run` | `false` | 只做 IK/校验，不运动 |
| `camera_mount_xyz` / `camera_mount_rpy` | `0 0.075 0.02` / `0 0 0` | 腕装位姿 |

接口：`/wrist_scan/status`（JSON：状态、视角数、覆盖率、点云帧数、
`runtime_replans`、`validity_checks`、`scene_objects_seen`）、
`/wrist_scan/planned_trajectory`（每条 `JointTrajectory`）、
`/wrist_scan/start`、`/wrist_scan/cancel`（`std_srvs/Trigger`）。
默认 `scan_auto_start=true`，等待 `scan_start_delay` 后自动开始。

覆盖率是**代理指标**，不代表“看到了所有表面”：它统计配置 ROI 内、沿相机
射线被观测到的体素（`scan_coverage_resolution`）。实测默认 9 个视角
（1 个顶视 + 8 个 55°）覆盖约 40–57%（随采集时序有波动），加可选 30° 低环
会更多；剩余部分是物体背面、桌面下方和可达视角以外的体积。约束转移在
路径很紧时可能回退无约束（会打 warning）。扫描默认**不**清空 Octomap——
两台相机从启动起就在建图；清空（`scan_clear_octomap:=true`）会让桌子在
扫描过程中重新长出来，远侧视角可能因此无法规划，直到桌子被重新观测到。

## 7. Launch 文件与脚本

| Launch 文件 | 启动内容 | 适用场景 |
| --- | --- | --- |
| `fake_control.launch.py` | `robot_state_publisher`、基于 `mock_components/GenericSystem` 的 `ros2_control_node`、joint state broadcaster、joint trajectory controller | 只需要执行链；不含 MoveIt 与 RViz |
| `obstacle_demo.launch.py` | `move_group` 与可选的 RViz，使用机械臂加夹爪的组合模型 | 只做规划，或控制栈已在别处运行 |
| `obstacle_fake.launch.py` | `fake_control.launch.py` 加 `obstacle_demo.launch.py`；可选合成点云与监督节点 | 完整干跑：规划、执行、重规划，不动真机 |
| `obstacle_gazebo.launch.py` | Gazebo Classic、`robot_state_publisher`、`spawn_robot.py`、控制器 spawner、`move_group`、可选 RViz | 物理仿真 |
| `d435i_avoidance.launch.py` | Gazebo、固定外置 D435i、组合模型、控制器、`move_group`、`d435i_supervisor`、RViz | D435i 深度点云 / Octomap 感知避障 |
| `d435i_wrist_scan.launch.py` | Gazebo、腕装 + 固定 D435i、`wrist_scan.py`、`move_group`、RViz | 腕装相机多视角扫描与 Octomap 融合 |
| `litearm_real_avoidance.launch.py` | 真机控制栈、`move_group`、RealSense、标定 TF、`cloud_envelope_filter`、`d435i_supervisor`、goal marker、RViz | 真机 D435i 感知避障 |

关键脚本：

| 脚本 | 作用 |
| --- | --- |
| `scene_builder.py` | 读取 `scene.yaml`，通过 `/apply_planning_scene` 把对象写进 PlanningScene |
| `synthetic_cloud.py` | 没有相机时在 `/synthetic_cloud` 发布长方体表面点云 |
| `avoid_supervisor.py` | 干跑栈的规划/执行/取消/重规划监督（失败撤退或停住） |
| `spawn_robot.py` | 把机器人插入 Gazebo，避开 `gazebo_ros/spawn_entity.py` 在 conda 环境下的 `lxml` 问题 |
| `gazebo_robot_description.py` | 只提供 Gazebo 侧 `robot_description` 参数，供 `gazebo_ros2_control` 读取；不发 TF |
| `spawn_model.py` | 从 SDF/URDF 文件插入 Gazebo |
| `camera_tf.py` | Gazebo 路径的 `base_link -> camera_link -> *_optical_frame` 静态 TF |
| `movable_block.py` / `move_block.py` | 驱动默认可改位物块 / 命令行客户端 |
| `dynamic_obstacle.py` | 通过 `/gazebo/set_entity_state` 驱动动态障碍 |
| `d435i_supervisor.py` | D435i 避障的位姿/关节目标、规划执行、剩余轨迹复检、停-重规划、失败撤退 |
| `camera_calibration_tf.py` | 把手眼 JSON 复合进 TF 树，发布 `base_link -> camera_link` |
| `goal_marker.py` / `goal_tool.py` | RViz 6-DOF 目标 marker / 命令行目标工具 |
| `wrist_scan.py` / `wrist_runtime_probe.py` | 腕装相机多视角扫描 / 运行时复检探针 |
| `d435i_probe.py` | Gazebo D435i 验收探针 |

## 8. 验收探针

干跑栈提供四个阶段验收探针和一个性能基线探针。每个探针都针对正在运行的栈：
验收探针只有全部检查通过才返回 `0`；基线探针采集到有效样本即返回 `0`。

| 探针 | 阶段 | 检查内容 |
| --- | --- | --- |
| `scene_probe.py` | 1 | 场景对象已进入 PlanningScene；规划轨迹的每个点都通过碰撞检查；用盒子包住目标后规划必须失败 |
| `margin_probe.py` | 2 | 手指包络覆盖夹爪张开行程；在包络外缘之外放小方块仍会碰撞，证明 margin 已生效 |
| `replan_probe.py` | 3 | 执行中注入障碍会触发取消与重规划；目标被挡住时触发低速撤退或安全停靠 |
| `safety_probe.py` | 4 | `/joint_states` 过期时监督节点拒绝新运动，且不发布任何轨迹 |
| `timing_probe.py` | 基线 | 固定起点/目标重复规划，输出规划墙钟与 MoveIt 内部耗时；逐点碰撞检查耗时 |
| `d435i_probe.py` | D435i | 点云/Octomap 就绪、位姿目标规划执行、确定性注入后复检/重规划 |
| `wrist_runtime_probe.py` | 腕装扫描 | 在轨迹中点注入方块，验证剩余轨迹复检/重规划 |

一条命令跑完四个干跑阶段：

```bash
ros2 run litearm_obstacle_avoidance acceptance_fake.sh --scene --margin --replan --safety
```

| 参数 | 增加的内容 |
| --- | --- |
| 无 | 只规划并执行到 ready 位形 |
| `--cloud` | 合成点云与 Octomap 就绪检查 |
| `--scene` | 阶段 1 场景探针 |
| `--margin` | 阶段 2 裕度探针 |
| `--replan` | 阶段 3 重规划探针；会启动监督节点 |
| `--safety` | 阶段 4 数据过期探针；会启动监督节点 |
| `--timing` | 性能基线探针；输出规划时间与碰撞检查耗时 |

**不要**在另一个栈占用同一 ROS domain 时运行 `acceptance_fake.sh`。脚本会
启动自己的栈并在退出时收栈；同一个 domain 里出现两套 `/controller_manager`
或 `/move_group` 会让探针报出假失败。脚本日志在
`/tmp/litearm_acceptance_fake.log`。

D435i Gazebo 验收用 `acceptance_d435i.sh`（见第 4 节）。

## 9. 静态场景

`config/scene.yaml` 用固定的 `base_link` 坐标系描述工位。它是数据，不是代码：
改这个文件就能改工位，然后重启 launch 或重新运行 `scene_builder.py`。

| 对象 | 形状 | 尺寸 | `base_link` 下的位姿 |
| --- | --- | --- | --- |
| `workbench` | box | 0.90 x 0.90 x 0.10 m | (0.10, 0.0, -0.07) |
| `fixture_pillar` | cylinder | 半径 0.04 m，高 0.28 m | (0.30, -0.25, 0.12) |
| `fixture_block` | box | 0.12 x 0.12 x 0.12 m | (-0.30, 0.15, 0.04) |

每个对象都把 `padding` 设为 0.01 m。该字段会放大图元，因为 Humble 的
`moveit_msgs/CollisionObject` 没有 padding 字段。工作台顶面在
z = -0.02 m，加 padding 后为 z = -0.01 m，与底座下表面留出 1 cm，避免起始状态
被判为碰撞。

这是测试工位，不是实测的生产工位。对真实工位下结论前，请把尺寸与位姿替换成
实测值。如果夹具挡住了验收目标，规划会（正确地）失败。

## 10. 夹爪模型与包络

组合模型由三个入口文件构建：

| 文件 | 硬件块 |
| --- | --- |
| `config/litearm_litegrip.urdf.xacro` | 真机，通过 `litearm_ros2_control` |
| `config/litearm_litegrip_fake.urdf.xacro` | 干跑用的 `mock_components/GenericSystem` |
| `config/litearm_litegrip_gazebo.urdf.xacro` | `gazebo_ros2_control/GazeboSystem`，并追加固定的 `world` link |

三个文件都包含 `config/litearm_litegrip.geometry.urdf.xacro`，因此机械臂几何、
夹爪安装变换与包络只维护一份。夹爪 link 统一使用 `litegrip_` 前缀，避免与
机械臂的 `base_link` 重名。

默认安装偏移是相对 `ee_link` 的 0.0538 m。它假定 10.3 mm 端盖已拆掉，夹爪
尾部凸台占据该空间。如果你的硬件保留端盖或使用转接板，覆盖这个值：

```bash
xacro config/litearm_litegrip.geometry.urdf.xacro \
    gripper_mount_xyz:="0 0 0.0641" gripper_mount_rpy:="0 0 0"
```

这套栈里夹爪没有状态来源。MoveIt 因此把 `gripper_opening_joint` 当作 0，即
闭合位，而物理夹爪可能处于张开状态。`config/litearm_litegrip.geometry.urdf.xacro`
用只参与碰撞的包络来补偿：包络覆盖手指全行程，并额外扩出
`gripper_envelope_margin`，默认 0.01 m。`config/litearm_litegrip.srdf` 禁用了
结构接触对，以及包络按设计包住的手指对。

**不要**在不修改 SRDF 的情况下传 `include_gripper_envelope:=false`。SRDF 的
`disable_collisions` 引用了包络 link；MoveIt 会拒绝引用不存在的 link。

规划组有两个：`litearm_arm` 从 `base_link` 到 `ee_link`，`gripper` 只含主动
关节 `gripper_opening_joint`。

## 11. 两个 supervisor 的分工

| 监督节点 | 使用的栈 | 特点 |
| --- | --- | --- |
| `avoid_supervisor.py` | 干跑 / Gazebo 避障（夹爪模型） | 关节目标、停-重规划、失败低速撤退；默认 `retreat_enabled=true` |
| `d435i_supervisor.py` | D435i Gazebo 感知 / 真机避障（arm-only） | 位姿或关节目标、传感器/Octomap 时效门控、剩余轨迹复检、跟踪误差看门狗 |

## 12. Gazebo Classic 的坑（本包已处理）

这些不是 MoveIt 的问题，但会让仿真看起来“没反应”：

1. **link/joint 同名**：sdformat9 把 link、joint、frame 放在同一个命名空间。
   litearm 描述里 link 和 joint 都叫 `joint1..joint7`，直接插入 Gazebo 会报
   `Joint ... has a name collision`，模型插件不加载。launch 只在送入 Gazebo 的
   那份 URDF 里把冲突 link 改成 `gz_joint1..`，MoveIt 模型保持原名。
2. **`package://` 网格**：Gazebo Classic 不认 ROS package URI，会去
   `models.gazebosim.org` 找；模型插入会卡住。launch 把 Gazebo 侧网格改写成
   `file://<package_share>/...` 绝对路径。
3. **空几何 dummy link**：`litegrip_gripper_opening_link` 没有几何/惯性，
   URDF→SDF 时会连同 `gripper_opening_joint` 一起被丢弃。launch 给这类关节子
   link 补一个极小惯性。
4. **TF 与 Gazebo 模型分离**：`robot_state_publisher` 用 MoveIt 模型发
   `joint1..` 的 TF；`gazebo_ros2_control` 通过 `gazebo_robot_description`
   节点读取带 `gz_joint1..` 的 Gazebo 模型。
5. **插件搜索路径**：launch 不用 `gazebo_ros/gzserver.launch.py`，而是直接起
   gzserver 并显式设置 `GAZEBO_PLUGIN_PATH` / `LD_LIBRARY_PATH`；否则
   `libgazebo_ros2_control.so` 静默不加载，`controller_manager` 不出现。
6. **夹爪 link 前缀**：`litearm_litegrip.geometry.urdf.xacro` include
   `litegrip_description` 时没有把 `link_prefix` 传进去，被包含文件的空
   默认值生效，夹爪的 `base_link` 与机械臂的 `base_link` 重名
   （`link 'base_link' is not unique`）。launch 会在展开后把夹爪 link 改名为
   `litegrip_*`（joint 名保持不变）。改模型后请重新检查是否有重名 link。

## 13. 环境隔离

所有 launch 文件都为节点设置 `ROS_DOMAIN_ID=42` 与 `ROS_LOCALHOST_ONLY=1`。
这是刻意的：让测试栈远离 domain 0 和网络上的其它机器人。用 `ros_domain_id:=`
或 `ros_localhost_only:=` 可以改变它。

在与这套栈通信的终端里，运行任何 `ros2` 命令前先设置同样的值：

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
```

`acceptance_fake.sh` 和 `acceptance_d435i.sh` 使用相同的默认值，并把它们传给
launch 文件。

## 14. 已知限制

- 干跑栈没有动力学。状态等于指令，因此只能验证执行链，不能验证控制品质。
  真实行为必须在机械臂上验证。
- Gazebo Classic 不支持 URDF mimic。两个夹爪手指在仿真里是被动关节；避障依赖
  MoveIt 侧的包络。
- 夹爪没有状态来源。碰撞检查使用保守包络，而不是实际开口。
- `scene.yaml` 是测试工位，没有按生产工位标定。
- 两个 supervisor 的语义都是停、重规划、继续，不是 MoveIt Servo 的实时避障。
  从发现障碍到新轨迹生效有秒级延迟。
- 单台固定相机看不到手臂背面和被物体挡住的部分。自滤波只去掉机器人，
  不会消除遮挡；相机看不到的地方用静态场景和保守地图兜底。
- 手眼误差几厘米就会让手臂漏进 Octomap。要检查点云和模型是否重合；
  相机碰过之后必须重新标定。
- Octomap 在规划期间仍在更新，OMPL 返回的路径可能被规划后校验判为无效。
  返回空轨迹时按 `max_no_path_retries` 重试，只有连续这么多次都为空才以
  “无路径”结束重规划；“被挡恢复”用另一本 `max_replans` 预算。
- 点云自滤波只能排除机器人当前位形；快速运动时的拖影可能短时进入地图。
- `padding_offset` 默认 0.01 m，是为了避免工作台栅格膨胀到机器人底座；
  要更大安全裕度时优先抬工位/降台面，不要只调这个值。
- Gazebo Classic 已 EOL；本包只针对 Humble + Gazebo 11。
- MoveIt 2.5.10 的 `move_group` 在关闭时可能崩溃；不影响关闭前的运行。
- 用 `SIGKILL`（或 `timeout`）结束 launch 可能留下 `scene_builder`、
  `gazebo_robot_description`、`movable_block` 或 Gazebo 进程。之后启动的
  `move_group` 可能收到旧的 planning-scene 对象，TF/仿真时间也会被污染
  （症状：`TF_OLD_DATA` 刷屏、机器人自身点云变成障碍、规划报 `99999`）。
  请用 Ctrl-C 正常停止，或在重启前清掉所有残留的 `litearm`/`gazebo` 进程。
- 控制栈退出时机械臂由固件保持；如果重力不是唯一负载，先支撑住。
