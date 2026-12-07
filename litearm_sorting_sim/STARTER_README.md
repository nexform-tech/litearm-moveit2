# 双臂协同分拣搬运赛「视觉分拣线」官方标准仿真场景（Starter Kit）

本仓库仅提供与比赛规则 1:1 对齐的**标准仿真场地、标准道具资产、通用双臂挂载接口与自动裁判评测模块**，**不包含任何视觉识别、抓取检测、逆解或轨迹规划算法方案**。各参赛队伍可自由选择合规的 7 轴机械臂、夹爪与自研算法接入本场景进行开发与自测。

支持 **双仿真后端（同一套 API、同一套场地配置与自动裁判）**：
- **MuJoCo 轻量版（`--backend mujoco`，推荐入门/笔记本开发）**：仅需 `pip install -r requirements-mujoco.txt`，普通 CPU/核显电脑即可在秒级启动，支持 `MJCF (.xml)` 与 `URDF (.urdf)` 机械臂模型；
- **Isaac Sim 版（`--backend isaac`，高保真渲染）**：基于 NVIDIA Isaac Sim 4.5 / 5.1 + Isaac Lab，支持 `URDF (.urdf)` 与 `USD (.usd)` 机械臂模型。

## 目录结构

- `configs/arena_layout.json`：标准 1200×600 mm 台面、四区尺寸、300 s 限时与关节限速配置（**请勿修改**）
- `configs/parts_catalog.json`：18 件标准得宝大颗粒积木尺寸与材质配置（**请勿修改**）
- `configs/robot_config.example.yaml`：自定义机械臂挂载模板（Isaac Sim / URDF / USD）
- `configs/robot_config_mujoco.example.yaml`：自定义机械臂挂载模板（MuJoCo / MJCF / URDF）
- `requirements-mujoco.txt`：MuJoCo 轻量版依赖清单
- `assets/`：标准得宝积木 STL 网格（带顶部空心凸点）与 1:1 毫米比例盒底哑光贴图
- `arena/`：
  - `layout.py`：场地坐标与随机工况生成
  - `robot_mount.py`：静态 XML（URDF/MJCF）+ 运行时模型合规校验（7 互异可动自由度、实测最大臂展 ≤ 800 mm、底座框、双腕相机）
  - `env.py`：Isaac Sim 后端（`SortingArenaEnv`）
  - `mujoco_env.py`：MuJoCo 轻量后端（`MujocoSortingArenaEnv`）
  - `referee.py`：自动裁判模块（300 s 截止冻结状态、严判入盒高度与静止状态、仅统计左臂↔右臂互撞）
- `scripts/generate_standard_assets.py`：标准得宝大颗粒 STL 与盒底贴图生成脚本
- `scripts/preview_arena.py`：空场预览脚本（支持 `--backend isaac|mujoco`）
- `scripts/check_robot_mount.py`：机械臂合规性与双腕相机视野自检脚本（实例化后完整校核再输出 `[PASS]`）
- `examples/template_controller.py`：极简接入空壳模板（同时兼容 Isaac Sim 与 MuJoCo）
- `tests/test_compliance.py`：合规性与自动裁判回归测试脚本
- `robots/`：存放参赛队自选机械臂与夹爪的 URDF / USD / MJCF 文件

## 快速开始（MuJoCo 轻量版，无需 RTX 显卡）

```bash
pip install -r requirements-mujoco.txt

# 初赛场景（颜色分类工单，无障碍物）
python scripts/preview_arena.py --backend mujoco --mode color --stage prelim

# 决赛场景（形状分类工单，含随机泡沫柱障碍物）
python scripts/preview_arena.py --backend mujoco --mode shape --stage final

# 运行合规性与裁判单元测试
python tests/test_compliance.py
```

## 快速开始（Isaac Sim 版）

```bash
# 初赛场景（颜色分类工单，无障碍物）
python scripts/preview_arena.py --backend isaac --mode color --stage prelim

# 决赛场景（形状分类工单，含随机泡沫柱障碍物）
python scripts/preview_arena.py --backend isaac --mode shape --stage final
```

## 接入自定义机械臂

1. 将机械臂 + 夹爪模型文件放入 `robots/<your_robot>/`（MuJoCo 支持 `.xml` / `.urdf`；Isaac Sim 支持 `.urdf` / `.usd`）。
2. 复制 `configs/robot_config_mujoco.example.yaml`（或 `configs/robot_config.example.yaml`）为 `configs/my_robot.yaml` 并修改关节名、初始姿态与腕部相机偏置。
3. 运行挂载校验（自动校核 7 互异可动自由度、实测最大臂展 ≤ 800 mm 并导出双腕相机首帧）：
   ```bash
   python scripts/check_robot_mount.py --backend mujoco --robot configs/my_robot.yaml
   # 或使用 Isaac Sim：
   python scripts/check_robot_mount.py --backend isaac --robot configs/my_robot.yaml
   ```
4. 参考 `examples/template_controller.py` 接入你的视觉与控制代码。
