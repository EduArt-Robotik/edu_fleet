find_package(ament_cmake_catch2 REQUIRED)
find_package(Catch2 3.4 REQUIRED)

ament_add_catch2(test_costmap_handler
  test_costmap_handler.cpp
)
target_link_libraries(test_costmap_handler
    PRIVATE
    Catch2::Catch2WithMain
)
target_include_directories(test_costmap_handler PRIVATE ${PROJECT_SOURCE_DIR}/include)
ament_target_dependencies(test_costmap_handler PUBLIC rclcpp geometry_msgs nav2_costmap_2d)

ament_add_catch2(test_path_handler
  test_path_handler.cpp
)
target_link_libraries(test_path_handler
    PRIVATE
    Catch2::Catch2WithMain
    eduard-fleet-mecanum-path-controller
)
