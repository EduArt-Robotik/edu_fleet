cmake_minimum_required(VERSION 3.8)
project(edu_fleet)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++20)# -O2)
endif()

## Dependencies
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(aruco_opencv_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(nav2_core REQUIRED)
find_package(pluginlib REQUIRED)


find_package(edu_robot REQUIRED)
find_package(edu_perception REQUIRED)

# optional packages
find_package(sick_lidar_localization_msgs)
find_package(accerion_driver_msgs)


## Build Defined ROS Messages
rosidl_generate_interfaces(${PROJECT_NAME}
# Messages
# Services
  "srv/GetTransform.srv"
# Actions
  "action/RobotRotate.action"
  "action/TritonDocking.action"
  DEPENDENCIES
  "edu_robot"
)
# Create a target that can be used by all buildiung targets when the custom message are required for them.
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

## Building Library and Nodes
add_subdirectory(src/lib)
add_subdirectory(src/node)
add_subdirectory(src/plugin)

## Installing of Content
install(
  DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY
    launch
    parameter
    maps
  DESTINATION share/${PROJECT_NAME}
)

set(TARGET_NODE_LIST
  pose_controller
  fleet_control_node
  twist_accumulator
  fleet_localization_node
  robot_localization_node
  collision_avoidance_lidar_node
  collision_avoidance_lidar_field_node
  robot_rotate_node
  robot_status_pub_node
)
if (${sick_lidar_localization_msgs_FOUND} AND ${accerion_driver_msgs_FOUND})
  set(TARGET_NODE_LIST
    ${TARGET_NODE_LIST}
    sick_line_controller_node
    sick_line_navigation_node
    sick_odometry_repeater_node
    sick_localization_pose_repeater_node
    triton_line_following_controller_node
    triton_pose_repeater_node
  )
endif()

install(
  TARGETS
    # nodes
    ${TARGET_NODE_LIST}
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS
    # libraries
    eduart-fleet-sensor-model
    eduart-fleet-kalman-filter
    eduart-fleet-transform
    eduart-fleet-controller
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS
  # plugins
  eduard-fleet-mecanum-path-controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

pluginlib_export_plugin_description_file(nav2_core src/plugin/mecanum_path_controller.xml)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  add_subdirectory(src/test)
  add_subdirectory(test/mecanum_path_controller)
endif()

ament_export_include_directories(
  include
)
ament_export_libraries(
  eduart-fleet-sensor-model
  eduart-fleet-kalman-filter
  eduart-fleet-transform
  eduart-fleet-controller
  eduard-fleet-mecanum-path-controller
)
ament_export_dependencies(
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  Eigen3
  std_srvs
  nav2_core
  pluginlib
)
ament_export_targets(
  export_${PROJECT_NAME}
)

ament_package()
