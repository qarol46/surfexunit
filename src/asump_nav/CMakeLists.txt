cmake_minimum_required(VERSION 3.8)
project(asump_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(asump_localization REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(message_filters REQUIRED)

include_directories(include)

# Библиотека с логикой контроллера
add_library(path_follower_core SHARED
  src/path_follower.cpp
)
ament_target_dependencies(path_follower_core
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  asump_localization
)

add_executable(stair_climber_node src/stairs_climbing_node.cpp)
ament_target_dependencies(stair_climber_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  cv_bridge
  message_filters
  tf2
  OpenCV
)

# Исполняемый файл ноды
add_executable(path_follower_node
  src/path_follower_node.cpp
)
target_link_libraries(path_follower_node path_follower_core)
ament_target_dependencies(path_follower_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  asump_localization
)

add_executable(obstacle_safety_gate_node
  src/obstacle_safety_gate_node.cpp
)

ament_target_dependencies(obstacle_safety_gate_node
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
)

install(TARGETS
  obstacle_safety_gate_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(mission_planner_node src/mission_planner_node.cpp)

ament_target_dependencies(mission_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_srvs
  visualization_msgs
  asump_localization
)

install(TARGETS
  mission_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(mission_executor_node src/mission_executor_node.cpp)

ament_target_dependencies(mission_executor_node
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  std_msgs
  std_srvs
  asump_localization
)

install(TARGETS
  mission_executor_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(dock_controller_node src/dock_controller_node.cpp)

target_include_directories(dock_controller_node PRIVATE ${OpenCV_INCLUDE_DIRS})

ament_target_dependencies(dock_controller_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  OpenCV
)

target_link_libraries(dock_controller_node ${OpenCV_LIBS})

install(TARGETS
  dock_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  stair_climber_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS path_follower_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS path_follower_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()