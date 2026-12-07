[English](README.md) | 简体中文

# litearm_dual_arm

双 LiteArm 的 MoveIt 2 集成。本包由 `litearm_description` 的单臂描述生成
双臂 URDF/SRDF，在一个 `move_group` 里提供 `left_arm`、`right_arm`、
`both_arms` 三个规划组，并共享同一份 Planning Scene。

> **状态：确定性仿真执行和真机入口都已落地。** 当前提供双臂模型、共享场景、
> 三组规划、互碰检查，以及 `dual_arm_bridge.py` + 双通道 action server 的
> 仿真执行；真机入口 `dual_arm_real.launch.py` 接两套
> `litearm_ros2_control` 的 `side:=left|right` 栈，默认只规划，执行需要
> 授权/急停/工作空间/标定门控。没有 Gazebo 物理引擎。
> 本包不带夹爪，链末端是 `left_ee_link` / `right_ee_link`。

## 1. 它解决什么问题

- **一个模型**：从单臂 URDF 派生两套带 `left_`/`right_` 前缀的链，挂在
  同一个 `world` 下；不复制网格，不维护第二份描述。
- **一个 Planning Scene**：左右臂、静态工位都在同一个 move_group 里。单臂
  规划时另一条臂仍在场景中作为障碍物，所以不会出现“两套单臂栈互相看不见”
  的互碰风险。
- **三个组**：`left_arm`、`right_arm`、`both_arms`。`both_arms` 是
  14 自由度联合组，用于双臂同时规划。
- **互避碰**：SRDF 只禁用每条臂内部的相邻对，左右臂之间的碰撞对全部保留；
  轨迹采样用 `/check_state_validity` 逐点复检。
- **确定性执行桥**：`dual_arm_bridge.py` 把 MoveIt 的 14 关节轨迹拆成左右
  7 关节，并发转发到两路 namespaced JTC action；单侧失败、取消或超时会取
  消另一侧并进入 fail-closed。离线仿真提供与真机同形的两路 action server。
- **同步搬运任务**：`task:=carry` 用两个虚拟夹持点搬运托盘，不需要夹爪；
  包含 IK、`both_arms` 起始规划、双笛卡尔路径、轴向同步、逐点互碰/几何
  复检和双臂执行指标。
- **交替作业任务**：`task:=alternating` 按阶段让左右臂轮流进入共享区，
  空闲臂保持原位并继续参与整机碰撞检查；单臂执行后检查空闲臂偏差。

## 2. 编译

在工作区根目录编译：

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select litearm_dual_arm
source install/setup.bash
```

**不要加 `--symlink-install`**：本工作区的 `litearm_ros2_control` 在
symlink install 下会失败（见工作区 README）。

本包依赖已安装的 `litearm_description`、`litearm_moveit_config`。模型生成器
默认从 ament 索引定位它们；也可以显式传路径。

本包脚本的 shebang 固定为 `/usr/bin/python3`，也就是 ROS Humble 使用的系统
Python 3.10。如果当前 shell 里 conda 的 `python3`（3.11）排在前面，`ros2 run`
仍会按 shebang 使用系统 Python；手工执行脚本时请显式用 `/usr/bin/python3`，
否则会因 `rclpy_pybind11` 的 ABI 不匹配而失败。

## 3. 离线规划与确定性执行

```bash
ros2 launch litearm_dual_arm dual_arm_sim.launch.py
```

这条命令启动：

| 节点 | 作用 |
| --- | --- |
| `robot_state_publisher` | 双臂 TF，根坐标系 `world` |
| `move_group` | 三个规划组 + 共享 Planning Scene |
| `litearm_dual_arm_sim` | 两路 `/left`、`/right` 状态 + 两路 JTC action server |
| `litearm_dual_arm_bridge` | 状态合并、14→7+7 轨迹拆分、失败取消 |
| `litearm_dual_arm_scene` | 把 `dual_static` 静态工位写入场景 |
| `rviz2` | 双臂 MotionPlanning 面板 |

在 RViz 里：

1. MotionPlanning → Planning Group 选 `both_arms`；
2. 拖动目标状态，按 **Plan**，确认轨迹；
3. 按 **Execute**：MoveIt 把轨迹经 bridge 发到两路仿真 action server；
4. 分别选 `left_arm` / `right_arm`，验证单臂执行时另一条臂保持不动。

`execute:=false` 退化为只规划：

```bash
ros2 launch litearm_dual_arm dual_arm_sim.launch.py execute:=false
```

这是确定性仿真，不是 Gazebo：没有重力、接触力和跟踪误差，只验证执行链路、
时间戳、同步和失败传播。

无显示环境：

```bash
ros2 launch litearm_dual_arm dual_arm_sim.launch.py use_rviz:=false
```

只看模型、不加载静态场景：

```bash
ros2 launch litearm_dual_arm dual_arm_sim.launch.py scene:=none
```

### 3.1 同步搬运（carry）

第一版 carry 不需要夹爪：左右工具被视为托盘的虚拟夹持点，工具 Z 轴朝上，
托盘由两个法兰从下方托住。任务会：

1. 用 `dual_carry.yaml` 的起始中心、间距和方向求起始位形；
2. `both_arms` 规划到起始位形并复检；
3. 左右分别做笛卡尔直线；
4. 用工具实际轴向坐标对齐两侧进度，拼成 14 关节同步轨迹；
5. 每个采样点检查互碰、间距、共面、位置和姿态；
6. 经 bridge 同时执行，并输出指标 JSON。

```bash
# 规划 + 仿真执行；默认写 /tmp/litearm_dual_carry_metrics.json
ros2 launch litearm_dual_arm dual_arm_sim.launch.py task:=carry

# 只规划
ros2 launch litearm_dual_arm dual_arm_sim.launch.py task:=carry execute:=false

# 一键验收（起栈、跑 carry、检查 JSON、收栈）
ros2 run litearm_dual_arm acceptance_carry.sh
ros2 run litearm_dual_arm acceptance_carry.sh --plan-only
```

任务场景是 `dual_carry_static`（只有工作台）。`task:=carry` 时不再启动通用
场景节点，避免两套场景叠在一起。配置在
[dual_carry.yaml](config/dual_carry.yaml)：

- `start_center`、`direction`、`distance_m`
- `hand_separation_m`、`separation_axis`
- 左右工具四元数
- 已验证的 `start_left_rad` / `start_right_rad`
- 速度、采样数、路径时长、容差

`start_left_rad` / `start_right_rad` 是针对当前“两臂 yaw=+90°”挂载验证过的
起始关节；启动时会用 FK 核对它们与目标工具位姿一致。改挂载、改台面或换
工具后必须重新求 IK 并更新这两组值，否则会明确报错。

当前实测：起始规划与 20 点复检通过；左右 Cartesian fraction 都是 1.0；
41 个同步采样点无碰撞、间距误差约 2e-6 m、位置误差约 2e-5 m；双臂执行
成功，同步误差约 3 ms。

### 3.2 共享工作空间交替作业

`task:=alternating` 按 [dual_alternating.yaml](config/dual_alternating.yaml)
的阶段顺序执行：

```text
both_arms 回 ready
  → left_arm 进入共享区
  → left_arm 回撤
  → right_arm 进入共享区
  → right_arm 回撤
  → both_arms 回 ready
```

单臂阶段只给 active 侧发轨迹；另一条臂保持当前状态，并继续参与
`/check_state_validity` 的整机碰撞检查。执行后检查空闲臂偏差。

```bash
ros2 launch litearm_dual_arm dual_arm_sim.launch.py task:=alternating
ros2 launch litearm_dual_arm dual_arm_sim.launch.py \
  task:=alternating execute:=false

ros2 run litearm_dual_arm acceptance_alternating.sh
ros2 run litearm_dual_arm acceptance_alternating.sh --plan-only
```

目标来自 `dual_goals.yaml` 的 `left_safe`/`right_safe`/`left_ready`/
`right_ready`/`both_ready`；场景是 `dual_alternating_static`（工作台）。
当前实测六个阶段全部规划/复检/执行成功，空闲臂偏差为 0，双臂阶段同步误差
约 3–10 ms。

### 3.3 MuJoCo 夹爪交接与 180° 重定向

`dual_arm_handover_mujoco.launch.py` 是带夹爪的 MuJoCo 物理入口，不替换上面的
确定性 sim。MoveIt 负责 IK、避碰规划和轨迹采样复检；MuJoCo 节点
`dual_arm_mujoco.py` 负责动力学、接触和夹爪；Planning Scene 里同步维护
`AttachedCollisionObject`，完成「world → attached left → attached right →
world」的抓取权转移。

夹爪通过 `config/dual_arm_mounts_litegrip.yaml` opt-in；默认
`dual_arm_mounts.yaml` 仍是 `tool: none`，上面的 carry/alternating 模型和测试
不受影响。

```bash
# 需要 MuJoCo 3.x（Humble 的系统 Python 3.10）
/usr/bin/python3 -m pip install mujoco

ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py
ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py use_rviz:=false
ros2 launch litearm_dual_arm dual_arm_handover_mujoco.launch.py viewer:=true

ros2 run litearm_dual_arm acceptance_handover_mujoco.sh
```

交接任务是有状态的：抓取、附着和交接权在各阶段之间传递，所以必须在执行模式下
运行。`execute:=false` 与 `--plan-only` 会在第一段笛卡尔路径停住，因为仿真里
的机械臂状态不会推进。

`task:=regrasp` 的阶段：

```text
左臂从 +Y 侧抓长条工件（y=+0.13）
  → 抬到交接位
  → 右臂从下方抓工件重心（左臂仍夹持）
  → Planning Scene 附着权 left → right
  → 左臂张开、撤退
  → 右臂绕世界 Z 转 180°
  → 右臂放到 x=0.40 的放置立柱
  → 张开、工件回到 world
```

指标写在 `--output`（默认 `/tmp/litearm_dual_handover_metrics.json`）：
每阶段的规划/复检/执行、附着与释放、工件位姿、`position_error_m`、
`orientation_error_rad`、`yaw_change_deg`、`min_object_z_m` 和 `dropped`。

限制：

- 仅仿真；没有真机授权/急停/标定门控。
- 挂载仍是台架参考值；交接位姿和工件尺寸是按当前 KDL IK/碰撞结果验证的，
  换挂载、换工件或换夹爪后必须重算。
- 取料/放置立柱是任务内可撤回的工装：取料后撤掉取料柱，放料前撤掉放置柱，
  放到位后再伸出，避免右臂小臂与立柱相撞。
- 夹爪力来自 MuJoCo 力限执行器，不是 LiteGrip CAN 力控。
- 夹爪闭合后用「运动学抓持」把工件每步对齐到夹爪基座 × 相对位姿，避免平行夹爪
  在毫米级对中误差和 weld 软约束下打滑；其余刚体/接触仍由 MuJoCo 计算，但这不是
  真机力控/摩擦模型。

## 4. 验收探针

`dual_arm_probe.py` 通过 `/plan_kinematic_path` 规划，再对轨迹均匀采样调用
`/check_state_validity`，输出 JSON：

```bash
ros2 run litearm_dual_arm dual_arm_probe.py --target both_safe
ros2 run litearm_dual_arm dual_arm_probe.py --target left_safe
ros2 run litearm_dual_arm dual_arm_probe.py --target right_safe --samples 31
```

规划并直接经 bridge 执行：

```bash
ros2 run litearm_dual_arm dual_arm_probe.py --target both_safe --execute
```

验证 RViz/MoveIt 的 Execute 路径（simple controller manager → bridge）：

```bash
ros2 run litearm_dual_arm dual_arm_probe.py \
  --target both_ready --via-move-action
```

判据：

- `planning.success = true`
- `validation.invalid_indices = []`
- `validation.contacts = []`
- `--execute` / `--via-move-action` 时 `execution.success = true`
- `success = true`

负向用例 `mutual_collision_case` 只检查目标位形本身，不规划：

```bash
ros2 run litearm_dual_arm dual_arm_probe.py \
  --target mutual_collision_case --check-state
```

这里 `success=true` 的含义相反：MoveIt 必须判该位形无效，并且
`cross_arm_contacts` 非空（出现 `left_*` ↔ `right_*` 接触对）。这是左右臂
互碰约束确实生效的负向证明。

默认输出 `/tmp/litearm_dual_arm_probe.json`。目标定义在
`config/dual_goals.yaml`；它们是验收用关节目标，不是业务任务。

## 5. 模型生成

launch 会自动调用生成器。手工检查输出：

```bash
ros2 run litearm_dual_arm generate_dual_arm_model.py --mode urdf
ros2 run litearm_dual_arm generate_dual_arm_model.py --mode srdf
ros2 run litearm_dual_arm generate_dual_arm_model.py --mode both
```

生成规则：

- 单臂 URDF 的所有 `link`/`joint` 加 `left_`/`right_` 前缀；
- `world` + `left_world_joint`/`right_world_joint` 固定挂载；
- SRDF 组：`left_arm`、`right_arm`、`both_arms`；
- 命名状态：`left_zero`/`right_zero`/`both_zero`、
  `left_ready`/`right_ready`/`both_ready`；
- `disable_collisions` 只保留同侧相邻对和 `world ↔ base_link`，**不**生成
  任何跨左右臂的禁用对。

## 6. 安装标定

`config/dual_arm_mounts.yaml` 的默认值是台架参考：

```text
left  base_link: [0.0,  0.38, 0.0]
right base_link: [0.0, -0.38, 0.0]
```

两臂并排、基座相距 0.76 m、同向 yaw=+90°，各自向 +X 伸展。**这不是实测值**，真机执行前
必须测量左右基座在 `world` 下的 xyz/rpy。推荐把实测值放在单独的站点文件
（本工位见 `config/dual_arm_mounts_bench.yaml`，`measured: true`），再用
`mounts_file:=` 传给 launch；出厂默认保持 `measured: false`，避免别人直接
拿你的安装几何去执行：

```bash
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  mounts_file:=$(ros2 pkg prefix litearm_dual_arm)/share/litearm_dual_arm/config/dual_arm_mounts_bench.yaml
```

改挂载后，`dual_goals.yaml` 里的目标也要重新做 FK/碰撞校验，不能直接沿用。
当前 `tool.type: none`；以后加圆柱工具时改为 `cylinder` 并填实测尺寸，
生成器会自动把 SRDF 组末端改成 `tool_link`。

## 7. 测试

```bash
colcon test --packages-select litearm_dual_arm --event-handlers console_direct+
colcon test-result --verbose
```

完整验收（起栈、执行四个目标、MoveGroup 路径、碰撞负向用例、fail-closed
停止后拒绝新目标、收栈）：

```bash
ros2 run litearm_dual_arm acceptance_dual_arm.sh
ros2 run litearm_dual_arm acceptance_dual_arm.sh --scene none
TARGETS="both_safe left_safe" ros2 run litearm_dual_arm acceptance_dual_arm.sh

# 同步搬运专项
ros2 run litearm_dual_arm acceptance_carry.sh
ros2 run litearm_dual_arm acceptance_carry.sh --plan-only

# 交替作业专项
ros2 run litearm_dual_arm acceptance_alternating.sh
ros2 run litearm_dual_arm acceptance_alternating.sh --plan-only
```

测试覆盖：

- 模型：前缀、`world` 挂载、三组、命名状态、跨臂碰撞对、工具开关；
- 配置：OMPL 组、控制器映射、目标关节集、关节限位、场景引用；
- 执行桥：14→7+7 名称映射、速度/加速度/时间戳保留、仿真初始位形解析；
- carry：配置几何、四元数误差、路径插值、14 关节同步轨迹、起始几何校验；
- alternating：阶段顺序、目标存在性、目标组与 active 侧一致性；
- launch：参数集合、`execute` 门控、`task` 任务和 bridge 节点。

## 8. 真机入口

前置条件：

- `litearm_ros2_control` 已支持 `side:=left|right`；
- 左右基座已按实际安装测量，所用 mounts 文件（如
  `dual_arm_mounts_bench.yaml`）的 `calibration.measured: true`；
- 两个 USB 口用 `/dev/serial/by-id/` 明确区分；
- 物理急停在岗、工作空间已清空。

### 8.1 外部启动左右控制栈，本 launch 只规划

```bash
# 终端 1：左臂
ros2 launch litearm_ros2_control litearm_control.launch.py \
  side:=left port:=/dev/serial/by-id/<left-arm>

# 终端 2：右臂
ros2 launch litearm_ros2_control litearm_control.launch.py \
  side:=right port:=/dev/serial/by-id/<right-arm>

# 终端 3：双臂 MoveIt + bridge，只规划
ros2 launch litearm_dual_arm dual_arm_real.launch.py
```

默认 `execute:=false`：bridge 只做状态合并，`move_group` 不允许执行。
`preflight:=true` 会启动只读预检，检查两套 controller_manager、JSB/JTC、
状态频率、action（`execute:=true` 时）和 TF；结果写到
`/tmp/litearm_dual_arm_preflight.json`。预检默认等控制栈起来后
`preflight_delay:=5.0` 秒才开始（`start_control:=true` 时从右臂栈启动后计时），
非零退出会按 `preflight_retries`（默认 1 次，间隔 `preflight_retry_delay:=3.0`）
重试，避开 spawner 启动时集中调用 `list_controllers` 的窗口。

然后用探针做只规划验收：

```bash
ros2 run litearm_dual_arm dual_arm_probe.py \
  --target both_safe --samples 20
```

### 8.2 由本 launch 一并启动两套 side 控制栈

```bash
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/<left-arm> \
  right_port:=/dev/serial/by-id/<right-arm>
```

`start_control:=true` 时两个端口必须显式给出；本 launch 会把
`start_robot_state_publisher:=false` 传给两侧，TF 由双臂模型统一发布。
右臂控制栈默认比左臂晚 `control_stagger:=3.0` 秒启动，避免两套栈同时发现、
同时调用服务；需要同时启动时传 `control_stagger:=0.0`。

### 8.3 门控执行

```bash
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/<left-arm> \
  right_port:=/dev/serial/by-id/<right-arm> \
  execute:=true \
  authorization:=I_UNDERSTAND_DUAL_ARM_MOTION \
  estop_verified:=true \
  workspace_verified:=true
```

`execute:=true` 同时要求：

- `authorization:=I_UNDERSTAND_DUAL_ARM_MOTION`；
- `estop_verified:=true`；
- `workspace_verified:=true`；
- 所用 mounts 文件（如 `dual_arm_mounts_bench.yaml`）的
  `calibration.measured: true`。

首轮只做单臂、小幅度、低速运动；确认后再做双臂。`dual_arm_real.launch.py`
不替代物理急停，bridge 的 `/litearm_dual_arm/stop` 只是 fail-closed 软件停止。

真机默认还会启动**实测状态的最小距离守护** `dual_arm_separation_guard.py`：
它读 `/left/joint_states`、`/right/joint_states` 和 `/robot_description`，
按双臂 URDF 的碰撞网格计算两臂最小距离；连续 `separation_guard_confirm`
次低于 `separation_guard_min_distance`（默认 0.03 m）就调用
`/litearm_dual_arm/stop`，由 bridge 取消两条上游轨迹。`execute:=false` 时
只记录不停止，`separation_guard:=false` 可整体关闭。它是软停，不能替代
物理急停；绕过 bridge 直接发给 JTC 的动作不在停止范围内。

执行桥还会在下发前做**参考轨迹预检**（`separation_precheck:=true`，默认开）：
把左右两段 7 关节轨迹按时间对齐，最多采样 `separation_precheck_samples`
（默认 80）个点，用同一套双臂 URDF 碰撞网格计算最小距离；低于
`separation_precheck_min_distance`（默认 0.03 m，独立于运行期守护的
`separation_guard_min_distance`）就整条拒绝，不会“先动再停”。它只在
`execute:=true` 时启用，`robot_padding_m` 不参与这项检查。

调参注意：`robot_padding_m` 只作用于机器人 vs world 场景物体；两臂互碰在
MoveIt 里属于 self-collision，用的是 unpadded collision env，padding 不会
让两臂保持距离（参数要写成 `robot_description_planning.default_robot_padding`
才会被读取，旧的 `planning.default_robot_padding` 无效）。因此两臂间距的
运行期兜底只有 `separation_guard_min_distance`：把它设成希望保留的最小实测
间距（例如 0.05~0.10 m），阈值越低越贴近，留给跟踪误差的余量越小。触发后
bridge stop 是锁存的，需要重启 bridge 才能继续。配合把
`bridge_max_joint_velocity` 降到 0.15 左右，可以减小跟踪误差和两套 JTC 的
不同步。参数定义和修改效果注释都在 `launch/dual_arm_real.launch.py` 的
`_declare_arguments()` 里。

预检阈值和守护阈值相互独立。一般让预检 ≥ 守护（例如预检 0.04、守护 0.03），
在轨迹下发前就拦掉；也可以把预检放宽（例如
`separation_precheck_min_distance:=0.02`），让近距离轨迹先执行、由守护在实测
距离低于 3 cm 时中途停车——后者会出现“动了再停”，只建议调试时用。

真机场景默认 `scene:=none`。`dual_static` 是台架参考场景，只有确认与实际
工位一致时才传 `scene:=dual_static`。

### 8.4 真机同步搬运任务（可选）

`task:=carry` 把确定性仿真里的同步搬运接到真机栈上，仍受上面的 execute 门控：

```bash
# 首轮：只规划
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/<left-arm> \
  right_port:=/dev/serial/by-id/<right-arm> \
  task:=carry

# 执行：在 8.3 的四道门控之外，确认工位已清空、托盘位姿与配置一致
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/<left-arm> \
  right_port:=/dev/serial/by-id/<right-arm> \
  task:=carry execute:=true \
  authorization:=I_UNDERSTAND_DUAL_ARM_MOTION \
  estop_verified:=true workspace_verified:=true
```

- `carry_start_mode`：默认 `ik`，用 `/compute_ik` 现场求起始位形；真机基座
  与台架不同，YAML 里的固定解会通不过 FK 核对。设成 `config` 才使用
  `start_left_rad` / `start_right_rad`。
- `task_scene`：默认 `none`，不注入台架参考工作台；确认 `dual_carry_static`
  与实际工位一致后再传。
- `task_plan_only:=true`：即使 `execute:=true` 也只规划。
- `task_output`：指标 JSON，默认 `/tmp/litearm_dual_carry_real_metrics.json`。
- `execute:=false` 时任务自动进入 `--plan-only`，不会创建 bridge action 依赖。
- 任务仍是无夹爪、无托盘物理的“两法兰同步轨迹”；真机端盘还需要工装、接触
  与力控，这一步不替代那些工作。

### 8.5 本工位运行指令（参考）

以下是 2026-11-30 本工位的实际运行记录：左臂 `395A39653135`、右臂
`395E39433135`，挂载使用实测站点文件 `dual_arm_mounts_bench.yaml`
（间距 0.6 m、yaw 270°、`measured: true`）。换线序、换安装或换工位后，
串口路径和站点文件必须同步修改。

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

**只规划（预检 + 探针）**

```bash
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395A39653135-if01 \
  right_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395E39433135-if01 \
  mounts_file:=/home/yrs/litearm_ws/install/litearm_dual_arm/share/litearm_dual_arm/config/dual_arm_mounts_bench.yaml \
  execute:=false
```

```bash
# 另一个终端：只规划验收探针。domain 必须与 launch 的固定值一致
source /opt/ros/humble/setup.bash
source ~/litearm_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 run litearm_dual_arm dual_arm_probe.py --target both_safe --samples 20
```

**门控执行**

```bash
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395A39653135-if01 \
  right_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395E39433135-if01 \
  mounts_file:=/home/yrs/litearm_ws/install/litearm_dual_arm/share/litearm_dual_arm/config/dual_arm_mounts_bench.yaml \
  execute:=true \
  authorization:=I_UNDERSTAND_DUAL_ARM_MOTION \
  estop_verified:=true \
  workspace_verified:=true
```

**carry：先只规划，再执行**

```bash
# 只规划
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395A39653135-if01 \
  right_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395E39433135-if01 \
  mounts_file:=/home/yrs/litearm_ws/install/litearm_dual_arm/share/litearm_dual_arm/config/dual_arm_mounts_bench.yaml \
  task:=carry \
  task_plan_only:=true \
  execute:=false

# 门控执行
ros2 launch litearm_dual_arm dual_arm_real.launch.py \
  start_control:=true \
  left_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395A39653135-if01 \
  right_port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_395E39433135-if01 \
  mounts_file:=/home/yrs/litearm_ws/install/litearm_dual_arm/share/litearm_dual_arm/config/dual_arm_mounts_bench.yaml \
  task:=carry \
  execute:=true \
  authorization:=I_UNDERSTAND_DUAL_ARM_MOTION \
  estop_verified:=true \
  workspace_verified:=true
```

> ⚠ `dual_goals.yaml` 和 `dual_carry.yaml` 的位形目前仍按 ±0.38 m、yaw +90°
> 的挂载验证。本工位（0.3 m、270°）执行前必须重新做 IK/FK 与碰撞校验；
> 未重新校核前只运行只规划命令。

## 9. 下一步

1. 用真机 side 栈跑通 `execute:=false` 的预检和只规划。
2. 低速单臂 → 低速双臂 → 现场标定与验收。
3. 端盘/交替作业等业务任务；可选 Gazebo/Octomap/双臂 supervisor。

## 10. 注意

- 真机入口默认只规划；`execute:=true` 才会动。不要用仿真验收替代真机。
- bridge 的 `/litearm_dual_arm/stop` 是 fail-closed 停止请求：触发后新的
  轨迹会被拒绝，必须重启 bridge 并查清原因。
- 双臂共享工作空间时，不要用两套独立的单臂 MoveIt 栈分别控制两条臂；
  它们看不到对方，互碰保护会失效。
- 真机急停始终是独立的安全手段，软件停止服务不能替代它。
