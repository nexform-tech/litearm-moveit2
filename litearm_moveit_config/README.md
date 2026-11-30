English | [简体中文](README.zh-CN.md)

# litearm_moveit_config

MoveIt 2 configuration for the LiteArm seven-axis arm: the SRDF, KDL
kinematics, joint limits, the OMPL pipeline, the controller mapping, and the
launch files. It plans the arm-only model, with no gripper.

The D435i perception and real-arm avoidance stack — hand-eye calibration,
the supervisor, the cloud envelope filter, the RViz goal marker, and the
command-line goal tool — now lives in
[`litearm_obstacle_avoidance`](../litearm_obstacle_avoidance/README.md).
This package keeps only the MoveIt configuration and the planning path.

## 1. Build

Build from the workspace root:

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**Do not add `--symlink-install`.** The `litearm-cpp` SDK is pulled into
`litearm_ros2_control` with `EXCLUDE_FROM_ALL`, so its CLI is never built while
its install rule still runs, and the symlink install fails.

## 2. Launch files

### 2.1 Planning demo without hardware

```bash
ros2 launch litearm_moveit_config demo.launch.py
```

This starts `move_group` and RViz with the arm description. Drag a target state
in the MotionPlanning panel and press **Plan**. Execution is not available:
this deployment's hardware component talks to a real board over USB, so without
an arm there is nothing to execute against.

Arguments: `use_rviz`, `ros_domain_id` (default 42), `ros_localhost_only`
(default true).

### 2.2 Real arm / MoveIt planning stack

```bash
ros2 launch litearm_moveit_config litearm_moveit.launch.py
```

This starts the direct-USB control stack, `move_group`, and RViz. Pass
`start_control:=false` when a control stack already runs elsewhere.

| Argument | Default | Effect |
| --- | --- | --- |
| `start_control` | `true` | start the direct-USB control stack |
| `use_rviz` | `true` | start RViz2 with the MoveIt MotionPlanning panel |
| `port` | empty | USB CDC device path; empty = auto-discovery |
| `clear_faults` | `true` | clear a latched arm fault before enabling |
| `sensors_3d_file` | empty | optional sensors_3d YAML for point cloud → Octomap |
| `shape_tf_cache_wait` | `0.05` | ShapeMask TF lookup wait (s) |
| `allow_move_group_execution` | `true` | let move_group / RViz Execute drive the arm |
| `rviz_config` | `rviz/moveit.rviz` | RViz layout |
| `log_level` | `info` | move_group log level |
| `ros_domain_id` | `42` | ROS domain for every node |
| `ros_localhost_only` | `true` | keep discovery on this machine |

## 3. Safety and known limitations

- This package is a planning configuration, not a safety-rated avoidance
  stack. The real-arm D435i avoidance (hand-eye calibration, supervisor,
  cloud envelope filter) is in
  [`litearm_obstacle_avoidance`](../litearm_obstacle_avoidance/README.md).
- On the real arm, keep the physical e-stop within reach. The firmware
  watchdog and the controller tolerances are the last protection layer.
- With MoveIt 2.5.10, `move_group` can crash while shutting down. This does
  not affect the run before shutdown.
- The arm is held by the firmware when the control stack deactivates; support
  it if gravity is not the only load.
