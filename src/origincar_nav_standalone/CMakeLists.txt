cmake_minimum_required(VERSION 3.8)
project(origincar_nav_standalone)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(angles REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_lib SHARED
  src/origincar_global_planner.cpp
  src/costmap_route_global_planner.cpp
  src/segment_bypass_planner.cpp
  src/rollout_planner.cpp
  src/tracking_route_provider.cpp
  src/origincar_ackermann_pure_pursuit_controller.cpp
  src/origincar_goal_checker.cpp
#   src/cone_detector.cpp
#   src/costmap_builder.cpp
)

target_include_directories(${PROJECT_NAME}_lib
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

ament_target_dependencies(${PROJECT_NAME}_lib
  ament_index_cpp
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_msgs
  nav2_smac_planner
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(${PROJECT_NAME}_lib
  yaml-cpp
)
#
# 节点可执行文件(新写的ROS IO包装)
add_executable(navigation_supervisor_node src/navigation_supervisor_node.cpp)
add_executable(global_planner_node src/global_planner_node.cpp)
add_executable(costmap_global_planner_node src/costmap_global_planner_node.cpp)
add_executable(local_avoidance_node src/local_avoidance_node.cpp)
add_executable(rollout_avoidance_node src/rollout_avoidance_node.cpp)
add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
add_executable(costmap_node src/costmap_node.cpp)
#
# foreach(node
#     navigation_supervisor_node
#     global_planner_node
#     local_avoidance_node
#     pure_pursuit_node
#     costmap_node)
#   target_link_libraries(${node} ${PROJECT_NAME}_lib)
#   ament_target_dependencies(${node}
#     ament_index_cpp
#     angles
#     geometry_msgs
#     nav2_costmap_2d
#     nav2_msgs
#     nav_msgs
#     rclcpp
#     rclcpp_action
#     sensor_msgs
#     std_msgs
#     tf2
#     tf2_geometry_msgs
#     tf2_ros
#   )
# endforeach()

target_include_directories(costmap_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_link_libraries(global_planner_node ${PROJECT_NAME}_lib)
target_link_libraries(costmap_global_planner_node ${PROJECT_NAME}_lib)
target_link_libraries(local_avoidance_node ${PROJECT_NAME}_lib)
target_link_libraries(rollout_avoidance_node ${PROJECT_NAME}_lib)
target_link_libraries(pure_pursuit_node ${PROJECT_NAME}_lib)
target_include_directories(global_planner_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_include_directories(costmap_global_planner_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_include_directories(local_avoidance_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_include_directories(rollout_avoidance_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_include_directories(pure_pursuit_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

target_include_directories(navigation_supervisor_node
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)

ament_target_dependencies(navigation_supervisor_node
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs
)

ament_target_dependencies(global_planner_node
  geometry_msgs
  nav2_costmap_2d
  nav_msgs
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_target_dependencies(costmap_global_planner_node
  geometry_msgs
  nav2_costmap_2d
  nav2_smac_planner
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_target_dependencies(local_avoidance_node
  geometry_msgs
  nav2_costmap_2d
  nav_msgs
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_target_dependencies(rollout_avoidance_node
  geometry_msgs
  nav2_costmap_2d
  nav_msgs
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

ament_target_dependencies(pure_pursuit_node
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_target_dependencies(costmap_node
  geometry_msgs
  nav2_costmap_2d
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(costmap_node
  yaml-cpp
)
#
# install(TARGETS
#     ${PROJECT_NAME}_lib
#     navigation_supervisor_node
#     global_planner_node
#     local_avoidance_node
#     pure_pursuit_node
#     costmap_node
#   ARCHIVE DESTINATION lib
#   LIBRARY DESTINATION lib
#   RUNTIME DESTINATION lib/${PROJECT_NAME}
# )

install(TARGETS
    ${PROJECT_NAME}_lib
    navigation_supervisor_node
    global_planner_node
    costmap_global_planner_node
    local_avoidance_node
    rollout_avoidance_node
    pure_pursuit_node
    costmap_node
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_dependencies(
  ament_index_cpp
  angles
  geometry_msgs
  nav2_costmap_2d
  nav2_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_costmap_filters
    test/test_costmap_filters.cpp
  )
  target_include_directories(test_costmap_filters
    PUBLIC
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  )
  ament_target_dependencies(test_costmap_filters
    nav2_costmap_2d
  )

  ament_add_gtest(test_pure_pursuit_lookahead
    test/test_pure_pursuit_lookahead.cpp
  )
  target_include_directories(test_pure_pursuit_lookahead
    PUBLIC
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  )
  target_link_libraries(test_pure_pursuit_lookahead
    ${PROJECT_NAME}_lib
  )
  ament_target_dependencies(test_pure_pursuit_lookahead
    geometry_msgs
    nav_msgs
    rclcpp
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
  )
endif()

ament_package()
