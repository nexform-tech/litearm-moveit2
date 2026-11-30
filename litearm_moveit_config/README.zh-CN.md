[English](README.md) | 简体中文

# litearm_moveit_config

LiteArm 七轴机械臂的 MoveIt 2 配置：SRDF、KDL 运动学、关节限位、OMPL
规划流水线、控制器映射和 launch 文件。它规划的是不含夹爪的臂模型。

D435i 感知和真机避障栈（手眼标定、supervisor、包络过滤、RViz 目标 marker
和命令行目标工具）已迁到
[`litearm_obstacle_avoidance`](../litearm_obstacle_avoidance/README.zh-CN.md)。
本包只保留 MoveIt 配置与规划链路。

## 1. 编译

在工作区根目录编译：

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**不要加 `--symlink-install`。** `litearm-cpp` SDK 以 `EXCLUDE_FROM_ALL`
被拉进 `litearm_ros2_control`，它的 CLI 不会编译，但 install 规则仍会执行，
symlink install 会失败。

## 2. Launch 文件

### 2.1 不接硬件的规划演示

```bash
ros2 launch litearm_moveit_config demo.launch.py
```

启动 `move_group` 和带机械臂描述的 RViz。在 MotionPlanning 面板里拖动目标
状态，按 **Plan**。这里不能执行：本部署的硬件组件通过 USB 直连真实控制板，
没有机械臂时没有可执行的对象。

参数：`use_rviz`、`ros_domain_id`（默认 42）、`ros_localhost_only`（默认 true）。

### 2.2 真机 / MoveIt 规划栈

```bash
ros2 launch litearm_moveit_config litearm_moveit.launch.py
```

启动直连 USB 控制栈、`move_group` 和 RViz。控制栈已在别处运行时加
`start_control:=false`。

| 参数 | 默认 | 作用 |
| --- | --- | --- |
| `start_control` | `true` | 启动直连 USB 控制栈 |
| `use_rviz` | `true` | 启动带 MoveIt MotionPlanning 面板的 RViz2 |
| `port` | 空 | USB CDC 设备路径；空 = 自动发现 |
| `clear_faults` | `true` | 使能前清除锁存的机械臂故障 |
| `sensors_3d_file` | 空 | 可选的 sensors_3d YAML（点云 → Octomap） |
| `shape_tf_cache_wait` | `0.05` | ShapeMask 查 TF 的等待时间（秒） |
| `allow_move_group_execution` | `true` | 允许 move_group / RViz Execute 驱动机器人 |
| `rviz_config` | `rviz/moveit.rviz` | RViz 布局 |
| `log_level` | `info` | move_group 日志级别 |
| `ros_domain_id` | `42` | 所有节点使用的 ROS 域 |
| `ros_localhost_only` | `true` | 只在本机发现 |

## 3. 安全和已知限制

- 本包是规划配置，不是安全认证的避障栈。真机 D435i 避障（手眼标定、
  supervisor、包络过滤）在
  [`litearm_obstacle_avoidance`](../litearm_obstacle_avoidance/README.zh-CN.md)。
- 真机上物理急停必须在手边；固件 watchdog 和控制器容差是最后一道保护。
- MoveIt 2.5.10 的 `move_group` 在关闭时可能崩溃；不影响关闭前的运行。
- 控制栈退出时机械臂由固件保持；如果重力不是唯一负载，先支撑住。
