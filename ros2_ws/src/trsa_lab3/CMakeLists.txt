cmake_minimum_required(VERSION 3.10)
project(trsa_lab3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(trsa_lab3_bt_nodes SHARED
  src/mission_types.cpp
  src/bt_nodes.cpp
)
target_include_directories(trsa_lab3_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(trsa_lab3_bt_nodes
  rclcpp
  rclcpp_action
  ament_index_cpp
  behaviortree_cpp
  geometry_msgs
  nav_msgs
  nav2_msgs
  sensor_msgs
  std_msgs
  rosgraph_msgs
  tf2
  tf2_geometry_msgs
)
target_link_libraries(trsa_lab3_bt_nodes
  yaml-cpp
  nlohmann_json::nlohmann_json
)

add_executable(mission_runner
  src/mission_runner.cpp
)
target_include_directories(mission_runner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mission_runner
  trsa_lab3_bt_nodes
  yaml-cpp
  nlohmann_json::nlohmann_json
)
ament_target_dependencies(mission_runner
  rclcpp
  ament_index_cpp
  behaviortree_cpp
)

install(TARGETS trsa_lab3_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS mission_runner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/verify_tables.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(trsa_lab3_bt_nodes)
ament_package()
