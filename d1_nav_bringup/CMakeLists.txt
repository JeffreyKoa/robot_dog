cmake_minimum_required(VERSION 3.8)
project(d1_nav_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/RunMapPostprocess.srv"
)

add_executable(tf_refresh src/tf_refresh.cpp)
ament_target_dependencies(tf_refresh
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_msgs
)
target_compile_features(tf_refresh PRIVATE cxx_std_17)
target_compile_options(tf_refresh PRIVATE -O3)

add_executable(pose_cache src/pose_cache.cpp)
ament_target_dependencies(pose_cache
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
)
target_compile_features(pose_cache PRIVATE cxx_std_17)
target_compile_options(pose_cache PRIVATE -O3)

add_executable(patrol_navigate src/patrol_navigate.cpp)
ament_target_dependencies(patrol_navigate
  rclcpp
  rclcpp_action
  nav2_msgs
  action_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
)
target_compile_features(patrol_navigate PRIVATE cxx_std_17)
target_compile_options(patrol_navigate PRIVATE -O3)

install(TARGETS
  tf_refresh
  pose_cache
  patrol_navigate
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  meshes
  xacro
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

# patrol_navigate 已 C++ 化（src/patrol_navigate.cpp），scripts/patrol_navigate.py 仅作参考不再安装
# 与 patrol_navigate 同目录，续巡裁剪逻辑（无 rclpy，便于桩测）
install(
  PROGRAMS scripts/patrol_resume_util.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/mapping_live_preview.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mapping_live_preview
)

install(
  PROGRAMS scripts/map_postprocess_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME map_postprocess
)

install(
  PROGRAMS scripts/save_map_and_postprocess.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
