cmake_minimum_required(VERSION 3.8)
project(kr6_cell)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(cell_scene_publisher src/cell_scene_publisher.cpp)
target_compile_features(cell_scene_publisher PUBLIC cxx_std_17)
ament_target_dependencies(cell_scene_publisher rclcpp visualization_msgs geometry_msgs)

install(TARGETS cell_scene_publisher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
