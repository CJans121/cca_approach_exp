cmake_minimum_required(VERSION 3.8)
project(cca_approach_exp)

# Set C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find required packages
# ROS packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nrg_manipulation_behaviors REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(ament_cmake_gtest REQUIRED)

# Specify the executable
add_executable(${PROJECT_NAME}_node src/${PROJECT_NAME}_node.cpp)

# ament_add_gtest(test_metrics test/test_metrics.cpp)
# target_link_libraries(test_metrics ${PROJECT_NAME})

# Specify ROS dependencies for the executable
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  geometry_msgs
  std_msgs
  Eigen3
  moveit_ros_planning_interface
  moveit_core
  robot_state_publisher
  visualization_msgs
  moveit_visual_tools
  tf2_eigen
)

# Install the executables 
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install other directories
install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
