cmake_minimum_required(VERSION 3.22)
project(kr6_benchmark)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
# ===== ÚJ: a /compute_ik service üzenettípusai (CHOMP) =====
find_package(moveit_msgs REQUIRED)
# ===== ÚJ vége =====
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
add_executable(kr6_benchmark src/kr6_benchmark.cpp)
target_include_directories(kr6_benchmark PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(kr6_benchmark PUBLIC cxx_std_20)
ament_target_dependencies(
  kr6_benchmark
  rclcpp
  moveit_msgs  # ===== ÚJ (CHOMP-hoz) =====
  moveit_ros_planning_interface
)

install(TARGETS kr6_benchmark DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()