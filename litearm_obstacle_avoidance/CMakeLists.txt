cmake_minimum_required(VERSION 3.10)
project(litearm_obstacle_avoidance)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_perception REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(GLUT REQUIRED)

# 可切换的机械臂 3cm 包络点云过滤（MoveIt padding 2cm + 额外 1cm），
# 同时负责 D435i 深度不连续处的飞点过滤。
add_executable(cloud_envelope_filter src/cloud_envelope_filter.cpp)
target_link_libraries(cloud_envelope_filter
  moveit_ros_perception::moveit_point_containment_filter
  moveit_ros_planning::moveit_robot_model_loader
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  Eigen3::Eigen
)
ament_target_dependencies(cloud_envelope_filter
  rclcpp sensor_msgs tf2 tf2_ros visualization_msgs interactive_markers
  moveit_core moveit_ros_planning moveit_ros_perception
)
install(TARGETS cloud_envelope_filter
  DESTINATION lib/${PROJECT_NAME}
)

# 配置 + Python 演示包：组合模型、SRDF、Octomap 配置、Gazebo world/model、
# RViz 布局、真机手眼标定与 launch 文件。
install(DIRECTORY config launch models rviz worlds
  DESTINATION share/${PROJECT_NAME}
)

# 静态环境 / 干跑栈：
#   scene_builder.py   把 scene.yaml 写进 PlanningScene
#   synthetic_cloud.py 无相机时打通 Octomap 链路
#   scene_probe.py     阶段 1 场景验收
#   gazebo_robot_description.py  只给 gazebo_ros2_control 提供 Gazebo 侧描述
#   acceptance_fake.sh 一键干跑验收
#
# D435i Gazebo 感知 / 真机避障：
#   spawn_model.py、camera_tf.py、movable_block.py、dynamic_obstacle.py
#   d435i_supervisor.py / d435i_probe.py / wrist_scan.py
#   camera_calibration_tf.py、goal_marker.py、goal_tool.py
#   acceptance_d435i.sh
install(PROGRAMS
  scripts/scene_builder.py
  scripts/scene_probe.py
  scripts/margin_probe.py
  scripts/avoid_supervisor.py
  scripts/gazebo_robot_description.py
  scripts/replan_probe.py
  scripts/safety_probe.py
  scripts/timing_probe.py
  scripts/spawn_robot.py
  scripts/synthetic_cloud.py
  scripts/camera_tf.py
  scripts/spawn_model.py
  scripts/movable_block.py
  scripts/move_block.py
  scripts/dynamic_obstacle.py
  scripts/d435i_supervisor.py
  scripts/d435i_probe.py
  scripts/wrist_scan.py
  scripts/wrist_runtime_probe.py
  scripts/camera_calibration_tf.py
  scripts/goal_marker.py
  scripts/goal_tool.py
  scripts/acceptance_fake.sh
  scripts/acceptance_d435i.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
