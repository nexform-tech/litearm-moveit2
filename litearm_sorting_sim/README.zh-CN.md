[English](README.md) | 简体中文

# litearm_sorting_sim

双 LiteArm SE + LiteGrip 接入「双臂协同分拣搬运赛·视觉分拣线」标准 MuJoCo 仿真场地的
完整仿真包。标准场地、道具、贴图与自动裁判来自
[dzecozel/visual_sorting_sim_starter](https://github.com/dzecozel/visual_sorting_sim_starter)，
本包只在其上完成：

1. **机械臂接入**：把 LiteArm SE + LiteGrip 生成标准接口要求的单臂模型（MJCF），
   两臂按 600 mm 间距、正面朝 +Y 挂到标准台面；
2. **双腕相机**：每臂 1 个腕部 D435i 等效 RGB-D，按真实侧装外参接入；
3. **视觉分拣**：只用双腕图像识别 18 件小件、3 个盒底工单与 3 件长条件；
4. **任务编排**：小件分类入盒、长条件双臂交接入格位、300 s 计时与自动裁判。

## 快速开始

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select litearm_sorting_sim
source install/setup.bash

# 1. 合规性与双腕相机首帧
ros2 run litearm_sorting_sim check_sorting_mount

# 2. 标准空场预览（无机械臂）
ros2 run litearm_sorting_sim preview_sorting_arena --mode color --stage prelim

# 3. 完整比赛仿真
ros2 run litearm_sorting_sim run_sorting_demo --mode color --stage prelim
```

`run_sorting_demo` 输出标准裁判 JSON（100 分制）。

### 实时界面 / 录制

```bash
# 打开 MuJoCo 实时窗口看整个分拣过程（关闭窗口即停止并按当前状态结算）
ros2 run litearm_sorting_sim run_sorting_demo --viewer --mode color --stage prelim

# 实时显示双腕相机画面（Tkinter 窗口；q/ESC 或关窗即停止）
ros2 run litearm_sorting_sim run_sorting_demo --show-cameras --mode color --stage prelim

# 两个窗口同时开
ros2 run litearm_sorting_sim run_sorting_demo --viewer --show-cameras --mode color --stage prelim

# 只看标准空场（默认就打开实时窗口；--headless 只导出 PNG）
ros2 run litearm_sorting_sim preview_sorting_arena --mode color --stage prelim
ros2 run litearm_sorting_sim preview_sorting_arena --headless --save-dir outputs/preview

# 无显示器 / 服务器：离屏录制旁观视角
ros2 run litearm_sorting_sim run_sorting_demo --video out.mp4
```

默认的 `run_sorting_demo` 是**无窗口**的离屏运行（为了速度和服务器/CI）；只有
`preview_sorting_arena` 默认开窗口。`--viewer` / `--show-cameras` 需要 `DISPLAY`；
没有显示器时用 `--video`。腕相机窗口用 Tkinter 实现（本机 pip 版 OpenCV 没有
HighGUI/GTK，`cv2.imshow` 不可用），画面约 10 Hz 刷新，任务结束后自动关闭。MuJoCo 查看器与离屏 Renderer 共用 GL 上下文，关闭窗口/退出时脚本会
直接结束进程，避免 GL 上下文 finalizer 的段错误。

> **解释器**：所有节点脚本 shebang 固定为 `/usr/bin/python3`（ROS Humble 的系统
> Python 3.10）。如果 shell 里 conda 的 `python3` 排在前面，请显式用
> `/usr/bin/python3` 或通过 `ros2 run` 启动。

## 依赖

```bash
# MuJoCo 轻量后端（CPU 即可；固定为实测版本）
/usr/bin/python3 -m pip install "mujoco==3.17.0" numpy scipy pyyaml pillow
# OpenCV：本机已有 python3-opencv；没有时装
sudo apt install python3-opencv
```

`package.xml` 把 `python3-mujoco` 写成 exec_depend 只用于文档化；MuJoCo 通常通过
pip 安装，不是 ROS 包。

## 目录

```text
litearm_sorting_sim/
├── configs/
│   ├── arena_layout.json                标准场地（勿改）
│   ├── parts_catalog.json               18 件标准积木（勿改）
│   └── litearm_litegrip.yaml            LiteArm + LiteGrip 接入配置
├── assets/                              标准积木 STL / 盒底贴图（来自 starter）
├── robots/litearm_litegrip/
│   ├── litearm_litegrip.urdf            单臂 + LiteGrip（相对网格路径）
│   ├── litearm_litegrip.xml             标准场地使用的 MJCF（含碰撞排除/指尖 pad）
│   └── meshes/*.obj                     抽稀后的网格（规避 MuJoCo STL 20 万面上限）
├── litearm_sorting_sim/
│   ├── arena/                           vendored 标准场地 + 自动裁判
│   ├── arm.py                           IK、碰撞复核、运动执行、任务级夹持
│   ├── perception.py                    腕相机检测（小件/盒贴图/长条件）
│   ├── task.py                          扫描→分拣→双臂交接状态机
│   ├── cli.py / check_mount.py / preview.py
├── scripts/generate_robot_asset.py      重新生成机器人与网格
└── test/test_smoke.py
```

## 机器人接入参数

[configs/litearm_litegrip.yaml](configs/litearm_litegrip.yaml)：

| 项 | 值 | 说明 |
| --- | --- | --- |
| `asset_type` | `mjcf` | 标准场地支持 MJCF / URDF；URDF 无法表达碰撞排除 |
| `left/right_base_xy` | `[-0.30, 0]` / `[0.30, 0]` | 间距 0.60 m，在 150×150 限定框内 |
| `base_yaw_deg` | `0` | LiteArm 正面是 base_link +Y；标准场地正面朝 +Y |
| `arm_joint_names` | `joint1..joint7` | 7 互异可动自由度 |
| `gripper_joint_names` | `gripper_opening_joint` | LiteGrip 单传动；两指用 MJCF equality 关联，控制器再按开合量同步指关节角以保证可视一致 |
| `default_*_arm_pos` | `[0,0,0,-1.5708,0,0,0]` | 工具轴水平、腕相机朝下的扫描位 |
| `cameras.wrist_*` | `ee_link`, `[0,0.075,0.02]`, `rpy[-90,0,-90]` | 与真实侧装腕相机一致；视线 = ee +X |

模型生成：

```bash
source /opt/ros/humble/setup.bash
source ~/litearm_ws/install/setup.bash
/usr/bin/python3 scripts/generate_robot_asset.py --force
```

生成脚本会：

* 从 `litearm_description` 取单臂 URDF，展开 `litegrip_description` 的 xacro 并挂到
  `ee_link`；
* 把 STL 顶点聚类抽稀成 OBJ（3 mm 网格），避免 MuJoCo 单网格 20 万面上限；
* 把两指整指碰撞替换成**不可见的指尖接触垫**（pad，查看器分组 4），避免闭合位
  凸包互顶；可见手指网格沿手指方向拉长到夹持点（视觉上就是手指面本身，不再有
  悬空的灰色方块）；
* 把 URDF 转成 MJCF，并按 URDF 相邻 link 补 `<contact><exclude>`。

## 感知与控制

* **扫描**：左腕默认视角 + 两个 joint1 偏移视角扫小件料区；右腕默认视角扫收纳盒；
  左腕移到料区上方扫长条件。所有目标位置都由腕相机 + 深度反投影得到。
* **小件**：HSV 颜色分割 → 连通域 → 深度反投影 → 顶面点云 → 最小外接矩形/高度，
  得到颜色、形状、XY 与偏航；多视角按 XY 合并。
* **收纳盒**：蓝盒内白色贴图 → 贴图内彩色/灰色图形 → 颜色或形状类别；缺失的盒
  用排列约束补齐。
* **大件**：木色顶面 OBB → 中心、长轴、端部。
* **抓取**：顶抓，阻尼最小二乘 IK + 多初值/多开合方向 + 碰撞复核；先到悬停位
  （+0.15/0.10/0.06 m 依可达性回退），再分段下降到抓取位。长方形按**短边**
  （宽 32 mm）夹取：开合方向沿长轴 +90°；方件/圆柱按 X 向开合。
* **放置**：右臂把工件移到收纳盒口上方 **2 cm**，张开夹爪让工件自由落入盒内，
  不再把指尖伸进盒里，避免蹭到盒壁把盒子推离原位。
* **执行**：标准场地只提供关节目标接口；本包用“任务级夹持”把工件刚性跟随 TCP。
  抓取点全部来自视觉，工件句柄只用于搬运。
* **双臂交接**：左臂夹一端 → 抬到公共区 → 右臂夹另一端 → 工件相对位姿转给右臂 →
  左臂松开 → 右臂放入格位；`handover_verified_bars` 传给裁判。
* **大件前补扫**：18 件小件处理完后，左腕重新扫左侧/中部台面（世界坐标
  `x <= 0.02`，刻意不含右侧收纳盒），把“已尝试但未成功入盒”的遗留小件补拣掉，
  确认台面没有遗留小件后再开始长条件交接；补拣受时间预算限制，最多到 238 s。

## 结果（seed 42, color, prelim）

| 项 | 结果 |
| --- | --- |
| 小件正确入盒 | 18 / 18 |
| 长条件入格位 | 3 / 3 |
| 双臂互撞 / 撞盒 / 撞障碍物 | 0 / 0 / 0 |
| 小件掉地 | 0 |
| 用时 | 277.6 s |
| 自动裁判总分 | 100 |
| 实测环境 | MuJoCo 3.17.0，Python 3.10.12，Ubuntu 22.04 |

> 上表结果来自 `requirements-mujoco.txt` 固定的 MuJoCo 3.17.0；任务流程未在
> MuJoCo 4.x 上验证——4.x 的接触/动力学变化会让同一 seed 得到 0 分，扩大版本
> 范围前必须重新跑完整 demo。
>
> 当前版本已去掉“抓取后瞬移工件”的 `place()`，改为先闭爪建立实际相对位姿、
> 机械臂实际运动到目标后再松爪（详见 `arm.py` / `task.py`）。这次回归是
> **真实运动 + 盒口上方 2 cm 松爪**口径的成绩。
>
> 本次回归中 `cylinder_blue_1` 被碰离检测位置后，`attach` 以 166 mm 的
> 期望位姿偏差判定“抓空”，随后由大件前补扫重新找到并补拣入盒。
> `ArmController.attach` 现在把 TCP→工件的平移与 `[0, 0, TIP_PAD_DROP]`
> 比较，而不只是看距离长度，偏心抓取会被跳过，避免把远处工件拖过台面。
> 小件在盒沿上方 5 cm 松爪，交接段从公共区上方 20 cm 下降，避免指尖擦到盒壁。
>
> `seed 42 / color / prelim` 的复现命令不变。

复现命令：

```bash
ros2 run litearm_sorting_sim run_sorting_demo --mode color --stage prelim --seed 42
```

> 不同 seed、shape 模式或 final 模式请用 `--seed/--mode/--stage` 复测；见
> `test/test_smoke.py` 和上一节的调试参数。

## 回归测试

```bash
cd ~/litearm_ws/src/litearm-moveit2/litearm_sorting_sim
source /opt/ros/humble/setup.bash && source ~/litearm_ws/install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q test
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 用来绕开本机 ROS 环境里 `launch_testing`
插件与 pytest 版本的冲突；不影响测试本身。

## 合规说明与已知边界

* 场地几何、道具尺寸和裁判规则来自官方 starter，未改数值。为 ROS 包化只改了两处：
  `arena/layout.py` 的 `REPO_ROOT` 指向 `share/litearm_sorting_sim`；
  `arena/mujoco_env.py` 的 joint 类型比较改成 `int(...)`，兼容 numpy 2 + mujoco 3.17
  （原写法 `np.int32(3) in (mjtJoint...)` 会误判为 False，导致机器人关节校验为空）。
* 控制器只读 `env.get_observations()` 的双腕图像、关节编码器和公开的场地/道具尺寸；
  不读取工件/收纳盒/格位/障碍物的仿真真值来求目标位姿。
* **任务级夹持**是标准场地没有夹爪接触接口时的工程折中：工件被刚性跟随 TCP，
  而不是靠摩擦/接触力夹持。抓取时用**指尖夹持垫中心**（沿工具 +Z 距 TCP 62.6 mm）
  对准工件中部，先闭合夹爪再记录实际相对位姿；放置时由机械臂实际运动到
  `T_obj_des @ inv(T_rel)` 并松爪，不再瞬移工件。检测结果关联到仿真工件句柄时会读取工件当前位姿
  （只用于选择被搬运的刚体；抓/放目标位姿仍来自视觉）。严格按“不得读取真值”
  的赛规，需要把这一步替换成接触级夹持；`ArmController.attach/place` 是替换点，
  感知与任务状态机不变。
* 同一条臂内部的 link-link 接触在 IK 复核里被忽略：URDF 碰撞网格是凸包，会高估
  真实间隙（典型 `joint2 ↔ joint4` 误报）。左↔右、臂↔盒/桌/障碍物的碰撞仍然检查。
* 小件/长条件之间的接触不计分（标准裁判也不统计），因此 IK 复核把道具视为可碰倒
  的障碍；实际比赛若要严格防碰倒，需要接触级抓取和更细的避让。
* shape 模式依赖形状分类；当前检测在密集料区偶尔把 2×4 误判为 2×2，color 模式
  不受影响。final 模式的泡沫柱检测/绕行仍需按现场种子复测。
