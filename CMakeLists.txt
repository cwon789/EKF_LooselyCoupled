cmake_minimum_required(VERSION 3.5)
project(MRDVS_fusion)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
)

# EKF library
add_library(ekf_3dof
  src/ekf_3dof.cpp
)

target_include_directories(ekf_3dof PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)

ament_target_dependencies(ekf_3dof
  rclcpp
)

target_link_libraries(ekf_3dof
  Eigen3::Eigen
)

# EKF Fusion Node
add_executable(ekf_fusion_node
  src/ekf_fusion_node.cpp
)

target_link_libraries(ekf_fusion_node
  ekf_3dof
)

ament_target_dependencies(ekf_fusion_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# InEKF library (SE2)
add_library(inekf_se2
  src/inekf_se2.cpp
)

target_include_directories(inekf_se2 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)

ament_target_dependencies(inekf_se2
  rclcpp
)

target_link_libraries(inekf_se2
  Eigen3::Eigen
)

# InEKF Fusion Node (SE2)
add_executable(inekf_fusion_node
  src/inekf_fusion_node.cpp
)

target_link_libraries(inekf_fusion_node
  inekf_se2
)

ament_target_dependencies(inekf_fusion_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# Test Publisher Node
add_executable(test_publisher
  src/test_publisher.cpp
)

ament_target_dependencies(test_publisher
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# Circular Motion Simulator Node
add_executable(circular_motion_simulator
  src/circular_motion_simulator.cpp
)

ament_target_dependencies(circular_motion_simulator
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# Install targets
install(TARGETS
  ekf_3dof
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  ekf_fusion_node
  inekf_fusion_node
  test_publisher
  circular_motion_simulator
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  inekf_se2
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install header files
install(DIRECTORY include/
  DESTINATION include
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Install scripts
install(PROGRAMS
  scripts/plot_comparison.py
  scripts/plot_ekf_performance.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
