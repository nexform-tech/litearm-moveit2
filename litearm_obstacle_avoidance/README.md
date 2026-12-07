English | [简体中文](README.zh-CN.md)

# litearm_obstacle_avoidance

`litearm_obstacle_avoidance` is the obstacle-avoidance package for the LiteArm
seven-axis arm, formed by merging the former `litearm_d435i_perception` and
`litearm_obstacle_avoidance` packages. It covers:

- the combined arm + LiteGrip description, SRDF, and gripper envelope;
- a dry-run stack on mock hardware, a Gazebo Classic physics stack, a static
  workcell, and acceptance probes;
- fixed external D435i perception in Gazebo, plus a wrist-camera multi-view
  scan;
- real-arm eye-to-hand D435i avoidance: hand-eye calibration TF, 3 cm envelope
  and flying-pixel filtering, and the supervisor's stop-and-replan loop;
- an RViz 6-DOF goal marker and a command-line goal tool.

Planning parameters (kinematics, joint limits, OMPL pipeline) come from
`litearm_moveit_config`. All commands below run from the workspace root,
`~/litearm_ws`.

## Requirements

| Item | Requirement |
| --- | --- |
| OS | Ubuntu 22.04 (jammy), x86_64 |
| ROS 2 | Humble Hawksbill |
| Workspace packages | `litearm_moveit_config`, `litearm_ros2_control`, `litearm_description`, `litegrip_description`, `litearm-cpp` |
| Arm | not required for the dry-run and simulation stacks; the real stack needs a direct-USB LiteArm |
| Display | optional; RViz needs one, the probes do not |
| Gazebo | Classic and `gazebo_ros2_control`, for `obstacle_gazebo` / `d435i_*` only |
| Camera | `realsense2_camera` for the real stack; `gazebo_plugins` for the simulated camera |

## 1. Build the workspace

```bash
cd ~/litearm_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**Do not** add `--symlink-install`. The workspace pulls the `litearm-cpp` SDK
into `litearm_ros2_control` with `EXCLUDE_FROM_ALL`, so the SDK's CLI executable
is never built, while its install rule still runs; the symlink install then
fails with `ament_cmake_symlink_install_targets() can't find`. Plain
`colcon build` builds every package in the workspace.

## 2. Run the dry-run stack

```bash
ros2 launch litearm_obstacle_avoidance obstacle_fake.launch.py
```

This starts the mock control stack, MoveIt, the static scene, and RViz. Wait
until the log reports `Configured and activated joint_trajectory_controller`
before sending a goal: the action server exists only after the spawner
activates it.

In RViz, use the **MotionPlanning** panel to set a goal and plan or execute.
For a headless run, add `use_rviz:=false` and drive the stack with the probe:

```bash
ros2 launch litearm_obstacle_avoidance obstacle_fake.launch.py use_rviz:=false
```

In a second terminal:

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
python3 "$(ros2 pkg prefix litearm_moveit_config)/lib/litearm_moveit_config/moveit_probe.py" --execute
```

Arguments understood by `obstacle_fake.launch.py`:

| Argument | Default | Effect |
| --- | --- | --- |
| `use_rviz` | `true` | start RViz with the MoveIt layout |
| `use_synthetic_cloud` | `false` | publish `/synthetic_cloud` and enable Octomap |
| `scene_file` | `config/scene.yaml` | static workcell; pass `''` to load no world objects |
| `start_supervisor` | `false` | start `avoid_supervisor.py` |
| `gripper_envelope_margin` | `0.01` | extra margin around the finger envelope, in metres |
| `ros_domain_id` | `42` | ROS domain for every node |
| `ros_localhost_only` | `true` | keep discovery on this machine |

## 3. Run the Gazebo avoidance simulation

```bash
ros2 launch litearm_obstacle_avoidance obstacle_gazebo.launch.py
```

For a headless run:

```bash
ros2 launch litearm_obstacle_avoidance obstacle_gazebo.launch.py \
    gui:=false use_rviz:=false start_supervisor:=true
```

The Gazebo stack replaces `mock_components` with the Gazebo Classic physics
engine. Controller names, the JTC action, and the probe interfaces stay the
same, so the package's probes can be reused against it.

The world geometry in `worlds/obstacle_avoidance.world` must match
`config/scene.yaml`. If you move a fixture in one file, move it in the other;
otherwise Gazebo and MoveIt disagree about where the obstacles are.

## 4. D435i perception in Gazebo

### Data flow

```text
Gazebo depth camera (libgazebo_ros_camera.so)
  -> /camera/depth/color/points        (frame_id=camera_depth_optical_frame)
  -> PointCloudOctomapUpdater          (config/sensors_3d_gazebo.yaml)
     - ShapeMask self-filter: drops points inside the robot's collision bodies
     - padding_offset inflates the map to reduce grazing plans
  -> Octomap (frame_id=base_link)
  -> /monitored_planning_scene
  -> OMPL collision checking / d435i_supervisor remaining-trajectory re-check
```

Topic names deliberately match the real `realsense2_camera`:

| Topic | Content |
| --- | --- |
| `/camera/depth/color/points` | Depth point cloud (consumed by MoveIt) |
| `/camera/depth/color/depth/image_raw` | Depth image, float32 (simulation plugin) |
| `/camera/color/image_raw` | Color image |
| `/camera/color/camera_info` | Color camera intrinsics |

`libgazebo_ros_camera.so` comes from `ros-humble-gazebo-plugins`. Without it,
Gazebo publishes no point cloud and `d435i_supervisor` refuses motion with
`no_sensor/no_octomap`.

### Launch

With a display:

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py
```

Without a display (acceptance or server):

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  gui:=false use_rviz:=false
```

The defaults are `ROS_DOMAIN_ID=42` and `ROS_LOCALHOST_ONLY=1`. In **every new
terminal** (`ros2 topic`, `ros2 run`, RViz, ...), export them first:

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
```

Otherwise the terminal and the simulation are in different ROS domains. The
symptoms are `Waiting for at least 1 matching subscription(s)...` hanging
forever, or `no node subscribes to /movable_block/target_pose`; the nodes are
running, they just cannot see each other.

Key launch arguments:

| Argument | Default | Purpose |
| --- | --- | --- |
| `gui` | `true` | Start gzclient |
| `use_rviz` | `true` | Start RViz2 with point cloud, image, and Octomap scene |
| `scene_file` | empty | Optionally load `config/scene.yaml`; by default only the camera Octomap is used |
| `camera_mount_file` | `config/camera_mount.yaml` | Camera mount pose, shared by Gazebo and TF |
| `start_camera` | `true` | Insert the Gazebo D435i; set `false` for a real or external camera |
| `sensor_heartbeat_topic` | `/camera/color/camera_info` | Small topic the supervisor uses to decide whether the sensor is alive |
| `start_movable_block` | `true` | Insert the block that can be repositioned at runtime |
| `movable_block_pose` | `0.30 0.55 -0.06` | Initial block position `x y z` (m, world/base_link) |
| `movable_block_yaw` | `0.0` | Initial block yaw around Z (rad) |
| `start_dynamic_obstacle` | `false` | Insert and drive `dynamic_obstacle`; off by default |
| `dynamic_mode` | `sweep` | `sweep` moves back and forth; `once` stops at the end |
| `dynamic_speed` | `0.20` | m/s |
| `extra_gazebo_args` | empty | Appended to gzserver, for example `--verbose` |

### Performance

This stack struggles on integrated graphics when the desktop has a heavy
background load. Measured on an i5-14450HX with integrated graphics while
VSCode and Firefox were open:

| Configuration | Main CPU | RTF |
| --- | --- | --- |
| 640×480/15 Hz, subsample=2, Octomap 5 Hz, GUI+RViz | move_group 65–99%, rviz2 53%, gzserver 34%, gzclient 15% | 0.745 |
| Current default (424×240, depth 10 Hz/color 5 Hz, subsample=2, Octomap 10 Hz/0.02 m, RViz 15 FPS) | Clearly lower | Close to 1.0 |

The planner itself is not the bottleneck. The cost comes from:

- **ShapeMask self-filtering** in `PointCloudOctomapUpdater`: every point is
  tested against the robot's collision bodies, so denser clouds and faster
  updates cost `move_group` more CPU;
- **RViz + Gazebo GUI** sharing integrated graphics for scene, cloud, and image
  rendering;
- The supervisor used to deserialize the whole `PointCloud2` to check sensor
  liveness; it now subscribes to CameraInfo heartbeats. The real launch watches
  both depth and color (`sensor_topics`), so either stream stopping refuses
  motion.

If the stack is still slow, try these in order:

1. **Keep only one interface**: `gui:=false use_rviz:=true`, or
   `gui:=false use_rviz:=false` for pure simulation.
2. In RViz Displays, turn off the color image. The raw camera point cloud is
   off by default; enable it only when you need it (the Octomap is under
   MotionPlanning, Scene Geometry).
3. Lower the resolution or frame rate in `models/d435i_camera.sdf`, raise
   `point_subsample` to 4 in `config/sensors_3d_gazebo.yaml`, or set
   `octomap_resolution` to 0.03. **Do not** drop `max_update_rate` below 5 Hz:
   the arm moves, so the cloud and the self-filtered robot pose differ in time,
   and slow updates leave ghost obstacles from the old arm pose. 10 Hz (the
   depth camera rate) is the default.
4. Use `top` and `gz stats` to separate the causes: high `gzserver` means
   camera rendering or physics; high `move_group` means cloud or Octomap; high
   `rviz2` means display content.

### Acceptance

```bash
ros2 run litearm_obstacle_avoidance acceptance_d435i.sh
```

Or step by step:

```bash
# Terminal 1: start the stack without a display
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  gui:=false use_rviz:=false

# Terminal 2: enter the same ROS domain as terminal 1 first
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

ros2 run litearm_obstacle_avoidance d435i_probe.py
```

`d435i_probe.py` checks the following in order:

1. The camera point cloud is publishing, a non-empty Octomap appears in
   `/monitored_planning_scene`, and the supervisor reports `octomap_seen=true`.
2. Return to `ready`, then use `/compute_fk` to convert a known reachable joint
   configuration into an `ee_link` pose and send it as a `PoseStamped` goal.
   `/compute_ik` plus OMPL plans and executes it; the position error must stay
   below 5 cm and the orientation error below 0.2 rad.
3. Return to `ready`.
4. Send another pose goal. Take the `ee_link` pose near the midpoint (50%) of
   the trajectory the supervisor just published, and move the Gazebo
   `dynamic_obstacle` there directly.
5. Expect the supervisor to re-check the remaining trajectory, cancel, and
   replan with `replans >= 1`, while the final state remains `succeeded`.

Step 4 is a deliberate **deterministic injection**: a fixed sweep does not
necessarily cross the current planned path, and acceptance needs a repeatable
trigger. **The dynamic obstacle is off by default**, so the default acceptance
run skips steps 4 and 5. Start with `start_dynamic_obstacle:=true` to exercise
dynamic replanning.

### Repositionable demo block (enabled by default)

After launch there is an orange-red block on the floor outside the workcell.
It is visual-only and `<static>true</static>`; `movable_block.py` changes its
world pose through `/gazebo/set_entity_state`. The D435i sees it at the new
position, and `/camera/depth/color/points`, the Octomap, and
`/monitored_planning_scene` update in real time.

No GUI is needed (`gui:=false` works). In another terminal, enter the same ROS
domain first, then run:

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

ros2 run litearm_obstacle_avoidance move_block.py 0.25 0.10 0.20
ros2 run litearm_obstacle_avoidance move_block.py 0.25 0.10 0.20 --yaw 0.785
ros2 run litearm_obstacle_avoidance move_block.py --reset
```

You can also use the ROS interfaces directly (`PoseStamped.header.frame_id`
accepts `world` or `base_link`):

```bash
ros2 topic pub --once /movable_block/target_point \
  geometry_msgs/msg/Point "{x: 0.25, y: 0.10, z: 0.20}"

ros2 topic pub --once /movable_block/target_pose \
  geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 0.25, y: 0.10, z: 0.20}, orientation: {w: 1.0}}}"

ros2 service call /movable_block/reset std_srvs/srv/Trigger
```

Once the block enters the Octomap, MoveIt treats it as an obstacle and plans
around it.

### Dynamic obstacle demo (disabled by default)

```bash
ros2 launch litearm_obstacle_avoidance d435i_avoidance.launch.py \
  start_dynamic_obstacle:=true dynamic_mode:=sweep
```

The block waits at the park position and does not move until you enable it:

```bash
ros2 service call /dynamic_obstacle/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /dynamic_obstacle/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /dynamic_obstacle/reset std_srvs/srv/Trigger
```

A fixed sweep does not necessarily cross the current planned path. To see
replanning live, send a pose goal that crosses the sweep while the arm is
executing, or use the deterministic injection in `d435i_probe.py`.

## 5. Real-arm D435i avoidance

```bash
ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py
```

The default starts the direct-USB control stack, move_group, the D435i, the
calibration TF, the supervisor, the goal marker, the envelope/flying-pixel
filter, and RViz. The arm model has no gripper. The launch does not start
Gazebo and does not use sim time.

Pass `start_control:=false` when a control stack already runs,
`start_camera:=false` when the driver runs elsewhere, and
`start_supervisor:=false` for a perception-only run.

### Hand-eye calibration

The real stack uses an eye-to-hand D435i calibration. `config/handeye/` may
contain calibration files from earlier sessions; treat every one of them as a
reference measurement for one camera and one mount, not a portable
calibration.

**The included calibration must not be trusted on your cell.** The hand-eye
transform is a physical measurement between the camera and the robot base. A
different robot, a different camera, a different mount, a moved or bumped
camera, or a recalled robot base makes the stored file wrong. Recalibrate, then
verify before driving the arm.

Recalibrate:

1. Mount the camera rigidly and do not move it after calibration. Moving the
   camera or the robot base invalidates the result.
2. Capture at least 16 eye-to-hand poses with a 6x6 ChArUco board (30 mm
   squares, 22.5 mm markers) fixed rigidly to the robot flange. Use 1280x720
   color images and record `T_base_flange` for each pose.
3. Read the actual D435i color intrinsics from `/camera/color/camera_info`.
   At 1280x720 the color `fx` is about 910, not 615. Run the eye-to-hand TSAI
   or PARK solve in HandEye Studio with the color intrinsics, check the
   reprojection error and residuals, and save the result.
4. Keep the convention: `T_base_cam` maps the camera frame into `base_link`.
   The camera frame is the color optical frame (x right, y down, z forward).
   `camera_calibration_tf.py` composes it with the driver's
   `camera_link -> camera_color_optical_frame` factory transform and publishes
   `base_link -> camera_link`.
5. Pass the new file to the launch:

   ```bash
   ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py \
     calibration_file:=$HOME/litearm_ws/handeye.json
   ```

   Keep `calibration_frame:=camera_color_optical_frame` unless the board was
   observed through the depth/IR stream. Set `camera_serial:=...` when more
   than one RealSense is attached.

Verify the calibration:

1. Start the stack and open RViz:

   ```bash
   ros2 launch litearm_obstacle_avoidance litearm_real_avoidance.launch.py \
     start_supervisor:=false
   ```

2. Enable the raw point cloud and compare it with the robot model. The arm and
   the base must line up; a few centimetres of offset is a calibration defect.
3. Check `/camera/depth/color/points_filtered`. The arm surface should be gone;
   leftover points on the arm mean the self-filter or the extrinsic is wrong.
4. Look at MotionPlanning > Scene Geometry. The Octomap must not grow over the
   arm, the base, or the table contact. Raise the base or crop the table region
   if it does.
5. Send a small goal with the e-stop in reach before trusting the calibration
   for larger motions.

### Real launch arguments

| Argument | Default | Effect |
| --- | --- | --- |
| `start_control` | `true` | start the direct-USB control stack |
| `start_camera` | `true` | start `realsense2_camera_node` |
| `camera_serial` | empty | pick the RealSense by serial |
| `start_supervisor` | `true` | plan, execute, and recheck the remaining trajectory |
| `start_goal_marker` | `true` | start the RViz 6-DOF goal marker |
| `retreat_enabled` | `false` | after the replan budgets run out, stop in place; `true` retreats to ready |
| `max_replans` | `20` | blocked-path recoveries; resets after each recovery that starts executing |
| `max_no_path_retries` | `3` | consecutive empty plans before "no path" is declared |
| `replan_budget_reset_on_success` | `true` | `false` = hard `max_replans` cap per goal |
| `velocity_scaling` | `0.08` | supervisor speed; keep 0.05 to 0.1 for first runs |
| `calibration_file` | the package's hand-eye JSON | hand-eye JSON; replace it with your own calibration |
| `calibration_frame` | `camera_color_optical_frame` | frame the hand-eye JSON uses |
| `shape_tf_cache_wait` | `0.5` | ShapeMask TF lookup wait, in seconds |
| `allow_move_group_execution` | `false` | let move_group/RViz Execute drive the arm; the real launch defaults to supervisor-only |
| `start_cloud_envelope_filter` | `true` | start the 3 cm robot-envelope / flying-pixel filter |
| `cloud_envelope_padding` | `0.03` | total envelope padding; 0.03 = 2 cm built-in + 1 cm extra |
| `cloud_envelope_enabled` | `false` | start with the filter on; toggle the RViz marker at runtime |
| `scene_file` | empty | optional static scene YAML |
| `ros_domain_id` | `42` | ROS domain for every node |
| `ros_localhost_only` | `true` | keep discovery on this machine |

The real launch watches both the depth and the color CameraInfo topics
(`sensor_topics`) and refuses motion when either stream, `/joint_states`, or
the Octomap is stale (`max_state_age=0.3`, `max_sensor_age=0.5`,
`max_octomap_age=1.5`). Planning uses the explicit current joint state and
rejects a `trajectory_start` that `FixStartStateCollision` moved away from it.
Execution stops when the actual tracking error exceeds
`max_tracking_error=0.1` rad. If `stale_octomap` fires on the real machine,
read `octomap_age` from `/d435i_supervisor/status` together with the actual
`/monitored_planning_scene` rate before changing `max_octomap_age`; set it to
0 to disable the check. With `allow_move_group_execution=false`, neither
RViz Execute nor `moveit_probe.py --execute` can bypass the supervisor; pass
`allow_move_group_execution:=true` only for a deliberate bring-up test.

### Envelope and flying-pixel filter

The real launch starts this package's C++ `cloud_envelope_filter` directly
(it is no longer started across packages by `litearm_moveit.launch.py`). It
turns `/camera/depth/color/points` into
`/camera/depth/color/points_envelope` for the Octomap.

It always runs a flying-pixel filter: each point is projected back to a pixel
with `/camera/depth/camera_info`, and pixels whose neighbourhood depth spread
exceeds `flying_pixel_depth_jump` (0.03 m, radius 1 px) are dropped. That
removes the fan of intermediate depth the D435i generates between the arm
silhouette and the table — the source of the staircase-shaped ghost voxels that
survive the 2 cm self-filter. The cloud does not need to be organized.

Click the green/gray sphere in the `/cloud_envelope_filter` interactive marker
to additionally toggle a 3 cm envelope around the robot collision model (2 cm
built-in + 1 cm extra). Green = on, gray = off. This is a model envelope, not a
manual cable selection; if the cable is more than 3 cm from the model, use
cable_guard or a manual region filter. When `start_cloud_envelope_filter` is
false, also change `point_cloud_topic` in `config/sensors_3d_real.yaml` back to
`/camera/depth/color/points`.

The sensor tuning is in `config/sensors_3d_real.yaml`. `padding_offset` is the
self-filter inflation, not the planning clearance. The first run at `0.02` m
works with a good extrinsic; raise it to `0.03` when the arm surface leaks into
the Octomap. The planning margin comes from `octomap_resolution`, the static
scene, and the low speed.

### Supervisor

`d435i_supervisor.py` plans, executes, and rechecks the remaining trajectory
after a scene update. A blocked point cancels the JTC goal and replans from the
current state. Two budgets decide when it gives up: `max_replans` (20) counts
blocked-path recoveries and resets whenever a recovered path starts executing,
so it caps consecutive failed recoveries rather than the whole goal;
`max_no_path_retries` (3) counts consecutive plans that return an empty
trajectory, and only that ends replanning as "no path". Set
`replan_budget_reset_on_success:=false` for a hard `max_replans` cap per goal.
With the default `retreat_enabled=false`, giving up ends in a `safe_stop` where
the arm is; with `retreat_enabled:=true`, it retreats to the ready pose at 0.05
scaling. `ignore_base_link_contacts` keeps the fixed base/table mounting
contact from being treated as a moving obstacle; contacts between `base_link`
and other robot links (for example `base_link` ↔ `ee_link`) are still checked.
A safe stop keeps the supervisor busy until the joint velocities fall below
`stop_velocity_tolerance` or `stop_wait_timeout` expires, so a new goal is not
planned from a still-moving state.

### Goal marker and goal tool

The RViz marker is placed at the current `ee_link`. Drag the blue box to move
and the x/y/z rings to rotate. While you drag, the node solves IK at 10 Hz and
publishes a ghost arm on `/display_planned_path`; the ghost is a preview and
does not move the arm. Right-click the marker for:

- Send goal: publish the pose to `/d435i_supervisor/goal_pose`;
- Home: send seven zero joint angles to `/d435i_supervisor/goal_joints`;
- Preview: run IK and OMPL and publish the trajectory without executing;
- Reset: move the marker back to the current `ee_link`;
- Cancel: call `/d435i_supervisor/cancel`.

The Home entry sends zeros. Change `home_positions` in the launch to
`[0.0, 0.0, 0.0, -1.5708, 0.0, 0.0, 0.0]` if you prefer the ready pose.

The command line tool prints the current pose and joint angles, and can send a
pose, a joint goal, or the zero pose:

```bash
ros2 run litearm_obstacle_avoidance goal_tool.py
ros2 run litearm_obstacle_avoidance goal_tool.py --home
ros2 run litearm_obstacle_avoidance goal_tool.py \
  --pose 0.25 0.0 0.25 3.14159 0.0 0.0
ros2 run litearm_obstacle_avoidance goal_tool.py \
  --joints 0 0 0 -1.5708 0 0 0
```

## 6. Wrist-mounted camera scan (optional)

The fixed external camera launch remains available. The wrist scan is a
separate launch and must not run at the same time (both publish
`/camera/...`):

```bash
# GUI
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py

# Headless
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py \
  gui:=false use_rviz:=false

# Only solve/validate the viewpoints, never move the arm
ros2 launch litearm_obstacle_avoidance d435i_wrist_scan.launch.py \
  gui:=false use_rviz:=false scan_dry_run:=true
```

The camera is a fixed robot link (`config/wrist_camera.xacro`) attached to
`ee_link`, so `robot_state_publisher` publishes the dynamic chain
`base_link -> ... -> camera_link -> camera_*_optical_frame`. The default mount
is **side-looking**: `camera_mount_xyz="0 0.075 0.02"`,
`camera_mount_rpy="0 0 0"` (camera +X = ee_link +X). Pointing the optical axis
along the tool axis (rpy `0 -pi/2 0`) makes the downward scan poses
kinematically unreachable on this arm — at the top/55° positions KDL returned
no solution for all tested seeds. Change the mount only after verifying with
`scan_dry_run:=true`.

`wrist_scan.py` generates a top view and a 55° ring (8 azimuths by default),
optionally a 30° front ring; solves IK with several seeds; validates each state;
orders views **top first and low ring last**; reaches each ring view through a
pre-view 8 cm above it and then descends; plans each leg with OMPL and executes
it on the JTC; and dwells at every view while `PointCloudOctomapUpdater` fuses
the cloud into the same `base_link` Octomap. Cross-workspace transfers carry a
path constraint keeping `ee_link` above `scan_safe_transfer_z` (0.30 m); if the
constrained plan fails, it retries unconstrained and logs a warning. Coverage
statistics use `/camera/depth/color/points_filtered`.

The launch runs **two depth cameras into one Octomap** using
`config/sensors_3d_wrist.yaml`: the fixed external D435i on
`/fixed_camera/depth/color/points` with `fixed_camera_*` frames, and the wrist
D435i on `/camera/...`. The fixed camera keeps a continuous global view of the
workcell; the wrist camera fills occlusions and near-field detail. No known
static scene is preloaded by default — the table and fixtures are observed by
the two cameras. `scene_file:=...` can still load an optional known scene.

During execution the scan also listens to `/monitored_planning_scene`. When the
Octomap or collision objects update, it re-checks the **remaining** trajectory
points with `/check_state_validity` (throttled by `scan_check_period`, starting
after `scan_check_lookahead`). If any sampled point is blocked, it cancels the
JTC goal, waits `scan_cancel_settle`, and replans from the current state, up to
`scan_max_exec_replans` times. Every planned trajectory is published on
`/wrist_scan/planned_trajectory`. This is stop-and-replan, not MoveIt Servo.

Deterministic validation:

```bash
ros2 run litearm_obstacle_avoidance wrist_runtime_probe.py
```

It waits for `/wrist_scan/planned_trajectory`, injects a 6 cm box at the first
long trajectory's midpoint, expects `runtime_replans >= 1`, then removes the
box. Exit code 0 means the recheck fired; 2 means it did not.

| Argument | Default | Purpose |
| --- | --- | --- |
| `scan_targets` | `0.10,0.0,0.10` | look-at points, `;` separated |
| `scan_radius` | `0.40` | camera-to-target distance (m) |
| `scan_elevations` | `90,55` | view elevations (deg); add `30` for a low front ring |
| `scan_azimuths` | `8` | views per ring |
| `scan_dwell` | `0.60` | settle time per view (s) |
| `scan_coverage_target` | `0.90` | early stop threshold (runs reach ~40–57%) |
| `scan_max_views` | `0` | cap on executed views (0 = all) |
| `scan_clear_octomap` | `false` | clear the map before scanning; false keeps the startup map |
| `scan_top_first` | `true` | top view first, descending elevations; low ring last |
| `scan_safe_transfer` | `true` | approach each ring view from an 8 cm pre-view; minimum-height path constraint on transfers |
| `scan_safe_transfer_z` | `0.30` | minimum `ee_link` height for constrained transfers (m) |
| `scan_approach_height` | `0.08` | pre-view height above the target view (m) |
| `scan_runtime_check` | `true` | re-check the remaining trajectory when the scene updates |
| `scan_check_period` | `0.50` | re-check throttle (s) |
| `scan_check_lookahead` | `0.40` | skip this much of the already-committed path (s) |
| `scan_check_stride` | `2` | sample every Nth remaining trajectory point |
| `scan_max_exec_replans` | `3` | replans per blocked trajectory segment |
| `scan_cancel_settle` | `0.50` | wait after canceling the JTC goal (s) |
| `scene_file` | empty | optional known static scene; empty uses the two cameras only |
| `start_fixed_camera` | `true` | run the fixed external D435i into the same Octomap |
| `fixed_camera_mount_file` | `config/fixed_camera_mount.yaml` | fixed camera mount pose/frames |
| `scan_roi_min` / `scan_roi_max` | `-0.40,-0.50,-0.05` / `0.60,0.50,0.45` | coverage ROI |
| `scan_dry_run` | `false` | IK/validity only, no motion |
| `camera_mount_xyz` / `camera_mount_rpy` | `0 0.075 0.02` / `0 0 0` | wrist mount |

Interfaces: `/wrist_scan/status` (JSON: state, views, coverage, cloud frames,
`runtime_replans`, `validity_checks`, `scene_objects_seen`),
`/wrist_scan/planned_trajectory` (each planned `JointTrajectory`),
`/wrist_scan/start` and `/wrist_scan/cancel` (`std_srvs/Trigger`). Auto-start is
on by default after `scan_start_delay`.

Coverage is a **proxy**, not a guarantee of "all surfaces": it counts voxels in
the configured ROI observed along camera rays at `scan_coverage_resolution`.
In testing, the default 9-view pattern observed roughly 40–57% of the
configured ROI, and the optional 30° ring adds more; the rest is occluded
volume behind objects, under the table, or outside the reachable viewpoints.
Constrained transfers can fall back to unconstrained planning on a tight path;
that is logged. The scan does **not** clear the Octomap by default because both
cameras have already been building it during startup; clearing it
(`scan_clear_octomap:=true`) makes the table reappear during the scan and far
views can become unplannable until it is re-observed.

## 7. Launch files and scripts

| Launch file | Starts | Use it when |
| --- | --- | --- |
| `fake_control.launch.py` | `robot_state_publisher`, `ros2_control_node` on `mock_components/GenericSystem`, joint state broadcaster, joint trajectory controller | you only need the execution chain; no MoveIt, no RViz |
| `obstacle_demo.launch.py` | `move_group` and optional RViz with the combined arm and gripper model | you want planning only, or a control stack is already running |
| `obstacle_fake.launch.py` | `fake_control.launch.py` plus `obstacle_demo.launch.py`; optional synthetic cloud and supervisor | full dry run: plan, execute, replan, no arm |
| `obstacle_gazebo.launch.py` | Gazebo Classic, `robot_state_publisher`, `spawn_robot.py`, controller spawners, `move_group`, optional RViz | physics simulation |
| `d435i_avoidance.launch.py` | Gazebo, fixed external D435i, combined model, controllers, `move_group`, `d435i_supervisor`, RViz | D435i depth cloud / Octomap avoidance |
| `d435i_wrist_scan.launch.py` | Gazebo, wrist + fixed D435i, `wrist_scan.py`, `move_group`, RViz | wrist-camera multi-view scan and Octomap fusion |
| `litearm_real_avoidance.launch.py` | real control stack, `move_group`, RealSense, calibration TF, `cloud_envelope_filter`, `d435i_supervisor`, goal marker, RViz | real-arm D435i avoidance |

Key scripts:

| Script | Role |
| --- | --- |
| `scene_builder.py` | reads `scene.yaml` and writes the objects into the PlanningScene through `/apply_planning_scene` |
| `synthetic_cloud.py` | publishes a box-surface point cloud on `/synthetic_cloud` when no camera is available |
| `avoid_supervisor.py` | dry-run planning/execution/cancel/replan supervisor (retreat or stop on failure) |
| `spawn_robot.py` | inserts the robot into Gazebo without the conda `lxml` problem in `gazebo_ros/spawn_entity.py` |
| `gazebo_robot_description.py` | provides only the Gazebo-side `robot_description` parameter for `gazebo_ros2_control`; publishes no TF |
| `spawn_model.py` | inserts SDF/URDF files into Gazebo |
| `camera_tf.py` | Gazebo-path static TF `base_link -> camera_link -> *_optical_frame` |
| `movable_block.py` / `move_block.py` | drive the repositionable block / command-line client |
| `dynamic_obstacle.py` | drive the moving obstacle through `/gazebo/set_entity_state` |
| `d435i_supervisor.py` | D435i pose/joint goals, planning and execution, remaining-trajectory re-check, stop-and-replan, retreat on failure |
| `camera_calibration_tf.py` | compose the hand-eye JSON into the TF tree and publish `base_link -> camera_link` |
| `goal_marker.py` / `goal_tool.py` | RViz 6-DOF goal marker / command-line goal tool |
| `wrist_scan.py` / `wrist_runtime_probe.py` | wrist-camera multi-view scan / runtime re-check probe |
| `d435i_probe.py` | Gazebo D435i acceptance probe |

## 8. Acceptance probes

The dry-run stack has four staged acceptance probes plus one performance
baseline probe. Each runs against a live stack: the acceptance probes exit `0`
only when every check passes, and the timing probe exits `0` once it has
collected a valid baseline.

| Probe | Stage | Checks |
| --- | --- | --- |
| `scene_probe.py` | 1 | scene objects are in the PlanningScene; every planned trajectory point passes collision checking; a goal wrapped in a box makes planning fail |
| `margin_probe.py` | 2 | the finger envelope covers the open-gripper travel; a small box just outside the envelope edge still collides |
| `replan_probe.py` | 3 | an obstacle injected mid-execution triggers cancel and replan; a blocked goal triggers a low-speed retreat or a safe stop |
| `safety_probe.py` | 4 | stale `/joint_states` makes the supervisor refuse new motion and publish no trajectory |
| `timing_probe.py` | baseline | repeated planning reports wall-clock and MoveIt internal time; per-point `/check_state_validity` calls report collision-check cost |
| `d435i_probe.py` | D435i | cloud/Octomap readiness, pose goal planning and execution, deterministic injection and replan |
| `wrist_runtime_probe.py` | wrist scan | inject a box at the trajectory midpoint and verify the runtime re-check/replan |

Run all four dry-run stages with one command:

```bash
ros2 run litearm_obstacle_avoidance acceptance_fake.sh --scene --margin --replan --safety
```

| Flag | Adds |
| --- | --- |
| none | plan and execute to the ready pose only |
| `--cloud` | synthetic point cloud and Octomap readiness check |
| `--scene` | stage 1 scene probe |
| `--margin` | stage 2 margin probe |
| `--replan` | stage 3 replan probe; starts the supervisor |
| `--safety` | stage 4 stale-data probe; starts the supervisor |
| `--timing` | performance baseline |

**Do not** run `acceptance_fake.sh` while another stack uses the same ROS
domain. The script starts its own stack and stops it on exit; two
`/controller_manager` or `/move_group` instances in one domain make the probes
report false failures. The script log is `/tmp/litearm_acceptance_fake.log`.

D435i Gazebo acceptance uses `acceptance_d435i.sh` (see section 4).

## 9. Static scene

`config/scene.yaml` describes the workcell in the fixed `base_link` frame. It
is data, not code: edit the file to change the cell, then restart the launch or
re-run `scene_builder.py`.

| Object | Shape | Size | Pose in `base_link` |
| --- | --- | --- | --- |
| `workbench` | box | 0.90 x 0.90 x 0.10 m | (0.10, 0.0, -0.07) |
| `fixture_pillar` | cylinder | radius 0.04 m, height 0.28 m | (0.30, -0.25, 0.12) |
| `fixture_block` | box | 0.12 x 0.12 x 0.12 m | (-0.30, 0.15, 0.04) |

Each object sets `padding` to 0.01 m. The field inflates the primitive, because
`moveit_msgs/CollisionObject` has no padding field in Humble. The workbench top
sits at z = -0.02 m and the padded top at z = -0.01 m, which leaves 1 cm below
the base so the start state is not in collision.

This is a test cell, not a measured production cell. Replace the dimensions
and poses with your own before drawing conclusions about a real workcell. If a
fixture blocks the acceptance goal, planning fails correctly.

## 10. Gripper model and envelope

The combined model is built from three entry points:

| File | Hardware block |
| --- | --- |
| `config/litearm_litegrip.urdf.xacro` | real arm through `litearm_ros2_control` |
| `config/litearm_litegrip_fake.urdf.xacro` | `mock_components/GenericSystem` for the dry run |
| `config/litearm_litegrip_gazebo.urdf.xacro` | `gazebo_ros2_control/GazeboSystem` plus a fixed `world` link |

All three include `config/litearm_litegrip.geometry.urdf.xacro`, so the arm
geometry, the gripper mounting transform, and the envelope are maintained in
one place. Gripper link names use the `litegrip_` prefix to avoid colliding
with the arm's `base_link`.

The default mounting offset is 0.0538 m from `ee_link`. It assumes the 10.3 mm
end cap is removed and the gripper boss occupies that space. If your hardware
keeps the cap or uses an adapter plate, override the value:

```bash
xacro config/litearm_litegrip.geometry.urdf.xacro \
    gripper_mount_xyz:="0 0 0.0641" gripper_mount_rpy:="0 0 0"
```

The gripper has no state source in this stack. MoveIt therefore treats
`gripper_opening_joint` as 0, the closed pose, while the physical gripper may be
open. The geometry file compensates with a collision-only envelope that covers
the full finger travel plus `gripper_envelope_margin`, 0.01 m by default.
`config/litearm_litegrip.srdf` disables the collision pairs that are
structural contacts or that the envelope is designed to contain.

**Do not** pass `include_gripper_envelope:=false` without also editing the
SRDF. The SRDF references the envelope links in `disable_collisions`; MoveIt
rejects a reference to a link that no longer exists.

The planning groups are `litearm_arm` from `base_link` to `ee_link`, and
`gripper` with the single active joint `gripper_opening_joint`.

## 11. The two supervisors

| Supervisor | Stack | Characteristics |
| --- | --- | --- |
| `avoid_supervisor.py` | dry-run / Gazebo avoidance (gripper model) | joint goals, stop-and-replan, low-speed retreat on failure; `retreat_enabled=true` by default |
| `d435i_supervisor.py` | D435i Gazebo / real-arm avoidance (arm-only) | pose or joint goals, sensor/Octomap freshness gating, remaining-trajectory re-check, tracking-error watchdog |

## 12. Gazebo Classic pitfalls (handled here)

These are not MoveIt problems, but they make the simulation appear unresponsive:

1. **link/joint name collisions**: sdformat9 puts links, joints, and frames in a
   single namespace. The litearm description names both links and joints
   `joint1..joint7`, so inserting it directly into Gazebo reports
   `Joint ... has a name collision` and model plugins do not load. The launch
   renames the colliding links to `gz_joint1..` only in the URDF sent to Gazebo;
   the MoveIt model keeps the original names.
2. **`package://` meshes**: Gazebo Classic does not understand ROS package URIs
   and looks on `models.gazebosim.org`, stalling model insertion. The launch
   rewrites Gazebo-side meshes to absolute `file://<package_share>/...` paths.
3. **Empty-geometry dummy links**: `litegrip_gripper_opening_link` has no
   geometry or inertia, so URDF to SDF conversion drops it together with
   `gripper_opening_joint`. The launch adds a minimal inertia to such child
   links.
4. **TF and the Gazebo model are separate**: `robot_state_publisher` publishes
   TF for `joint1..` from the MoveIt model; `gazebo_ros2_control` reads the
   Gazebo model with `gz_joint1..` from the `gazebo_robot_description` node.
5. **Plugin search path**: the launch does not use
   `gazebo_ros/gzserver.launch.py`; it starts gzserver directly and sets
   `GAZEBO_PLUGIN_PATH` / `LD_LIBRARY_PATH` explicitly. Otherwise
   `libgazebo_ros2_control.so` silently fails to load and `controller_manager`
   never appears.
6. **Gripper link prefix**: `litearm_litegrip.geometry.urdf.xacro` includes
   `litegrip_description` without passing `link_prefix`, so the included file's
   empty default wins and the gripper's `base_link` collides with the arm's
   (`link 'base_link' is not unique`). The launches post-process the expanded
   URDF and rename the gripper links to `litegrip_*`; joint names are unchanged.
   If you change the model, re-check for duplicate link names.

## 13. Environment isolation

Every launch file sets `ROS_DOMAIN_ID=42` and `ROS_LOCALHOST_ONLY=1` for its
nodes. This is deliberate: it keeps the test stack away from domain 0 and from
other robots on the network. Pass `ros_domain_id:=` or `ros_localhost_only:=`
to change it.

In a terminal that talks to the stack, set the same values before you run any
`ros2` command:

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
```

`acceptance_fake.sh` and `acceptance_d435i.sh` use the same defaults and pass
them to the launch file.

## 14. Known limitations

- The dry-run stack has no dynamics. State equals command, so the execution
  chain is tested but control quality is not. Real behaviour must be verified
  on the arm.
- Gazebo Classic does not support URDF mimic. The two gripper fingers are
  passive there; avoidance relies on the MoveIt-side envelope.
- The gripper has no state source. Collision checks use the conservative
  envelope, not the actual opening.
- `scene.yaml` is a test workcell. It is not calibrated to a production cell.
- Both supervisors stop, replan, and continue. They are not MoveIt Servo's
  real-time avoidance; several seconds can pass between detecting an obstacle
  and executing a new trajectory.
- One fixed camera cannot see behind the arm or behind objects. The self-filter
  removes the robot, not the occlusion; use a static scene and a conservative
  map where the camera cannot see.
- A hand-eye error of a few centimetres leaks the arm into the Octomap. Verify
  the point cloud/model alignment and recalibrate after any camera bump.
- The Octomap keeps updating during planning, so a path returned by OMPL may
  fail the post-planning validation. Empty plans are retried up to
  `max_no_path_retries`; blocked-path recoveries use the separate `max_replans`
  budget.
- Point cloud self-filtering only removes the robot's current configuration.
  Fast motion can leave brief trails in the map.
- `padding_offset` defaults to 0.01 m so the workbench grid does not inflate
  into the robot base. For more safety margin, raise the workcell or lower the
  table first.
- Gazebo Classic is end-of-life. This package targets Humble and Gazebo 11 only.
- With MoveIt 2.5.10, `move_group` can crash while shutting down. This is an
  upstream issue and does not affect the checks before shutdown.
- Killing a launch with `SIGKILL` (or `timeout`) can leave `scene_builder`,
  `gazebo_robot_description`, `movable_block`, or Gazebo processes alive; a
  later `move_group` may then receive stale planning-scene objects, and TF/sim
  time can be polluted (symptoms: `TF_OLD_DATA` floods, self-filtered robot
  points becoming obstacles, planning failing with `99999`). Stop with Ctrl-C,
  or kill all stale `litearm`/`gazebo` processes before restarting.
- The arm is held by the firmware when the control stack deactivates; support
  it if gravity is not the only load.
