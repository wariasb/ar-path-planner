cmake_minimum_required(VERSION 3.10)
project(path_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ar_interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(path_planner_node src/main.cpp)
ament_target_dependencies(path_planner_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  ar_interfaces
  OpenCV
)

install(TARGETS path_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config nominal_path
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
