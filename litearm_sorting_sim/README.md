English | [简体中文](README.zh-CN.md)

# litearm_sorting_sim

A complete simulation package that mounts two LiteArm SE arms with LiteGrip grippers on the
standard MuJoCo arena for the "dual-arm collaborative sorting and handling contest, visual
sorting line". The standard arena, props, stickers, and automatic referee come from
[dzecozel/visual_sorting_sim_starter](https://github.com/dzecozel/visual_sorting_sim_starter);
this package only adds the following on top:

1. **Robot integration**: generate the single-arm model (MJCF) required by the standard
   interface from LiteArm SE + LiteGrip, and mount two arms 600 mm apart, facing +Y, on the
   standard table.
2. **Wrist cameras**: one D435i-equivalent RGB-D camera per arm, mounted with the real
   side-mount extrinsics.
3. **Visual sorting**: detect the 18 small parts, the three bin-bottom work orders, and the
   three long bars using only the two wrist images.
4. **Task orchestration**: sort small parts into bins, hand the long bars over between the
   arms into the slots, 300 s timing, and the automatic referee.

## Quick start

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select litearm_sorting_sim
source install/setup.bash

# 1. Compliance check and first frames from both wrist cameras
ros2 run litearm_sorting_sim check_sorting_mount

# 2. Standard empty-arena preview (no robots)
ros2 run litearm_sorting_sim preview_sorting_arena --mode color --stage prelim

# 3. Full contest simulation
ros2 run litearm_sorting_sim run_sorting_demo --mode color --stage prelim
```

`run_sorting_demo` prints the standard referee JSON on the 100-point scale.

### Live viewer and recording

```bash
# Open the MuJoCo live viewer for the whole sorting run (close the window to stop and score the current state)
ros2 run litearm_sorting_sim run_sorting_demo --viewer --mode color --stage prelim

# Show both wrist cameras live (Tkinter window; q/ESC or closing the window stops the run)
ros2 run litearm_sorting_sim run_sorting_demo --show-cameras --mode color --stage prelim

# Open both windows together
ros2 run litearm_sorting_sim run_sorting_demo --viewer --show-cameras --mode color --stage prelim

# Preview the empty arena only (the viewer opens by default; --headless exports PNGs)
ros2 run litearm_sorting_sim preview_sorting_arena --mode color --stage prelim
ros2 run litearm_sorting_sim preview_sorting_arena --headless --save-dir outputs/preview

# No display / server: record the spectator view offscreen
ros2 run litearm_sorting_sim run_sorting_demo --video out.mp4
```

`run_sorting_demo` runs **headless** offscreen by default (for speed and for servers/CI);
only `preview_sorting_arena` opens a window by default. `--viewer` and `--show-cameras`
require `DISPLAY`; use `--video` without a display. The wrist-camera window uses Tkinter
(the pip OpenCV on this machine has no HighGUI/GTK, so `cv2.imshow` is unavailable), refreshes
at about 10 Hz, and closes automatically when the task ends. The MuJoCo viewer and the
offscreen renderer share the GL context; when the window closes or the run exits, the script
ends the process directly to avoid a segfault in the GL-context finalizer.

> **Interpreter**: every node script pins its shebang to `/usr/bin/python3` (the system
> Python 3.10 shipped with ROS Humble). If a conda `python3` comes first in your shell, launch
> with `/usr/bin/python3` explicitly or through `ros2 run`.

## Dependencies

```bash
# MuJoCo lightweight backend (CPU is enough; pinned to the tested version)
/usr/bin/python3 -m pip install "mujoco==3.17.0" numpy scipy pyyaml pillow
# OpenCV: python3-opencv is already installed on this machine; install it if missing
sudo apt install python3-opencv
```

`package.xml` lists `python3-mujoco` as an exec dependency for documentation only; MuJoCo is
normally installed through pip, not as a ROS package.

## Layout

```text
litearm_sorting_sim/
├── configs/
│   ├── arena_layout.json                Standard arena (do not change)
│   ├── parts_catalog.json               The 18 standard blocks (do not change)
│   └── litearm_litegrip.yaml            LiteArm + LiteGrip integration config
├── assets/                              Standard block STLs / bin stickers (from the starter)
├── robots/litearm_litegrip/
│   ├── litearm_litegrip.urdf            Single arm + LiteGrip (relative mesh paths)
│   ├── litearm_litegrip.xml             MJCF used by the standard arena (contact excludes, fingertip pads)
│   └── meshes/*.obj                     Decimated meshes (avoids MuJoCo's 200k-triangle STL limit)
├── litearm_sorting_sim/
│   ├── arena/                           Vendored standard arena + automatic referee
│   ├── arm.py                           IK, collision checks, motion execution, task-level grasping
│   ├── perception.py                    Wrist-camera detection (small parts / bin stickers / bars)
│   ├── task.py                          Scan → sort → dual-arm handover state machine
│   ├── cli.py / check_mount.py / preview.py
├── scripts/generate_robot_asset.py      Regenerate the robot and meshes
└── test/test_smoke.py
```

## Robot integration parameters

[configs/litearm_litegrip.yaml](configs/litearm_litegrip.yaml):

| Item | Value | Notes |
| --- | --- | --- |
| `asset_type` | `mjcf` | The standard arena supports MJCF and URDF; URDF cannot express contact excludes |
| `left/right_base_xy` | `[-0.30, 0]` / `[0.30, 0]` | 0.60 m apart, inside the 150×150 mm allowed frame |
| `base_yaw_deg` | `0` | LiteArm faces base_link +Y; the standard arena requires +Y |
| `arm_joint_names` | `joint1..joint7` | Seven distinct movable DoFs |
| `gripper_joint_names` | `gripper_opening_joint` | Single LiteGrip drive; the two fingers are linked by an MJCF equality, and the controller also syncs the finger joint angles from the opening for consistent visuals |
| `default_*_arm_pos` | `[0,0,0,-1.5708,0,0,0]` | Scan pose with the tool axis horizontal and the wrist camera looking down |
| `cameras.wrist_*` | `ee_link`, `[0,0.075,0.02]`, `rpy[-90,0,-90]` | Matches the real side-mounted wrist camera; line of sight = ee +X |

Generate the model:

```bash
source /opt/ros/humble/setup.bash
source ~/litearm_ws/install/setup.bash
/usr/bin/python3 scripts/generate_robot_asset.py --force
```

The generator:

* reads the single-arm URDF from `litearm_description`, expands the `litegrip_description`
  xacro, and attaches it to `ee_link`;
* decimates the STLs into OBJs by vertex clustering (3 mm grid) to stay under MuJoCo's
  200k-triangle-per-mesh limit;
* replaces the whole-finger collision with **invisible fingertip contact pads** (viewer geom
  group 4) to avoid convex-hull interpenetration at the closed position, and stretches the
  visible finger mesh along the finger to the grasp point (visually it is the finger face
  itself, with no floating gray blocks);
* converts the URDF to MJCF and adds `<contact><exclude>` for URDF-adjacent links.

## Perception and control

* **Scanning**: the left wrist scans the small-part region from the default view plus two
  joint1-offset views; the right wrist scans the bins from its default view; the left wrist
  moves above the bar region to scan the bars. Every target position comes from the wrist
  cameras and depth back-projection.
* **Small parts**: HSV color segmentation → connected components → depth back-projection →
  top-face point cloud → minimum-area rectangle / height, yielding color, shape, XY, and yaw;
  views are merged by XY.
* **Bins**: white sticker inside each blue bin → colored or gray shape on the sticker → color
  or shape class; missing bins are filled in with a permutation constraint.
* **Bars**: wood-colored top-face OBB → center, long axis, and ends.
* **Grasping**: top grasp with damped least-squares IK, multiple seeds and opening directions,
  and collision checks; the arm first moves to a hover pose (+0.15/0.10/0.06 m fallbacks by
  reachability) and then descends in segments to the grasp pose. Rectangles are grasped by the
  **short edge** (32 mm width): the opening direction is the long axis +90°; squares and
  cylinders open along X.
* **Placement**: the right arm moves the part **2 cm above the bin opening**, opens the
  gripper, and lets the part fall into the bin. The fingertips no longer enter the bin, so they
  cannot brush the walls and push the bin out of place.
* **Execution**: the standard arena only exposes joint targets; this package uses "task-level
  grasping" to make the part follow the TCP rigidly. All grasp points come from vision; the
  object handle is used only for transport.
* **Dual-arm handover**: the left arm grips one end → lifts to the public area → the right arm
  grips the other end → the relative part pose is transferred to the right arm → the left arm
  releases → the right arm places the bar into the slot; `handover_verified_bars` is passed to
  the referee.
* **Re-scan before the bars**: after the 18 small parts, the left wrist re-scans the left and
  center table (world `x <= 0.02`, deliberately excluding the right-hand bins) and re-picks
  small parts that were attempted but not placed, confirming the table is clear before starting
  the bar handover. Recovery is time-budgeted to 238 s at most.

## Results (seed 42, color, prelim)

| Item | Result |
| --- | --- |
| Small parts correctly binned | 17 / 18 |
| Bars in slots | 3 / 3 |
| Inter-arm collisions / bin collisions / obstacle collisions | 0 / 0 / 0 |
| Small parts dropped to the floor | 0 |
| Elapsed time | 279.7 s |
| Automatic referee total | 87 |
| Tested environment | MuJoCo 3.17.0, Python 3.10.12, Ubuntu 22.04 |

> The results above are from the MuJoCo version pinned in `requirements-mujoco.txt` (3.17.0).
> The task flow is not validated on MuJoCo 4.x: contact/dynamics changes there make the same
> seed score 0, so do not widen the pin without re-running the full demo.
>
> This version no longer teleports parts with `place()` after grasping. It closes the gripper
> first, records the actual relative pose, moves the arm to the target, and only then opens the
> gripper (see `arm.py` / `task.py`). This regression is the **real motion + release 2 cm above
> the bin opening** result.
>
> In this run `cylinder_blue_1` was knocked away from its detected position; the pre-bar
> re-scan found it again and recovered it into the bin. One small part was outside the
> referee's strict in-bin volume at scoring time, so the result is 17/18.
> `ArmController.attach` checks the TCP-to-part distance and treats a large offset as a missed
> grasp, skipping it instead of dragging a distant part across the table (the old behavior
> could knock the bins away). Taking all 18 parts in a real contest would need another re-scan
> and retry of that part; the current implementation prefers losing one part over raising a
> bin-collision or dragging penalty.
>
> The reproduction command for `seed 42 / color / prelim` is unchanged.

Reproduce:

```bash
ros2 run litearm_sorting_sim run_sorting_demo --mode color --stage prelim --seed 42
```

> For other seeds, shape mode, or final mode, re-test with `--seed/--mode/--stage`; see
> `test/test_smoke.py` and the debug options above.

## Regression tests

```bash
cd ~/litearm_ws/src/litearm-moveit2/litearm_sorting_sim
source /opt/ros/humble/setup.bash && source ~/litearm_ws/install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q test
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` works around a conflict between the `launch_testing`
plugin in the local ROS environment and the pytest version; it does not affect the tests.

## Compliance and known boundaries

* The arena geometry, prop dimensions, and referee rules come from the official starter, with
  no values changed. Two edits were needed for the ROS package: `arena/layout.py` points
  `REPO_ROOT` at `share/litearm_sorting_sim`, and `arena/mujoco_env.py` compares joint types
  with `int(...)` for numpy 2 + mujoco 3.17 compatibility (the original
  `np.int32(3) in (mjtJoint...)` misjudges to False and leaves the robot joint validation
  empty).
* The controller reads only `env.get_observations()` (both wrist images, joint encoders) and
  the public arena/prop dimensions; it does not read simulator ground truth for parts, bins,
  slots, or obstacles when computing target poses.
* **Task-level grasping** is an engineering compromise because the standard arena has no
  gripper contact interface: the part follows the TCP rigidly instead of being held by friction
  or contact forces. At grasp time the **fingertip pad center** (62.6 mm below the TCP along the
  tool +Z) is aligned with the middle of the part; the gripper closes first, then the actual
  relative pose is recorded. At placement time the arm physically moves to
  `T_obj_des @ inv(T_rel)` and opens, with no part teleport. Associating detections with
  simulator object handles reads the current object pose (only to choose the rigid body to
  transport; grasp and place target poses still come from vision). Strictly following the "no
  ground truth" contest rule would require replacing this step with contact-level grasping;
  `ArmController.attach/place` is the replacement point, and perception and the task state
  machine stay unchanged.
* Link-to-link contacts within the same arm are ignored during IK checks: the URDF collision
  meshes are convex hulls and overestimate the real clearance (a typical false positive is
  `joint2 ↔ joint4`). Left↔right and arm↔bin/table/obstacle collisions are still checked.
* Contacts between small parts and bars are not scored by the standard referee, so IK checks
  treat props as obstacles that may be knocked over. Strictly preventing topples in a real
  contest needs contact-level grasping and finer avoidance.
* Shape mode depends on shape classification; the current detector occasionally misclassifies a
  2×4 as a 2×2 in dense part regions. Color mode is unaffected. The foam-pillar detection and
  avoidance in final mode still need re-testing per venue seed.
