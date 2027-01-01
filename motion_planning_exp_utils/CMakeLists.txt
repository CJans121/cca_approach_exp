cmake_minimum_required(VERSION 3.8)
project(motion_planning_exp_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_cmake_gtest REQUIRED)

# Include headers
include_directories(
  include
)

# Add library
add_library(${PROJECT_NAME} src/${PROJECT_NAME}/${PROJECT_NAME}.cpp src/${PROJECT_NAME}/query_sampling.cpp)

# Link against ROS libraries
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  tf2_eigen
  Eigen3
)
target_link_libraries(${PROJECT_NAME} yaml-cpp)

# Install libraries 
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(
  DIRECTORY include/
  DESTINATION include
)

# Export for downstream ROS packages
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  tf2_eigen
  Eigen3
)

# Tests
ament_add_gtest(${PROJECT_NAME}_test test/${PROJECT_NAME}/${PROJECT_NAME}_test.cpp)
target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
