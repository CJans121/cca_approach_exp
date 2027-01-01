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
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(motion_planning_exp_utils REQUIRED)
find_package(cca_ros REQUIRED)
find_package(cca_ros_util REQUIRED)
find_package(ros_cpp_util REQUIRED)

# Non-ROS packages
find_package(Eigen3 REQUIRED)
find_package(cc_affordance_planner REQUIRED)
find_package(affordance_util REQUIRED)

# Specify the executable
add_executable(${PROJECT_NAME}_node src/${PROJECT_NAME}_node.cpp)

# Link against Non-ROS libraries
target_link_libraries(${PROJECT_NAME}_node affordance_util::affordance_util cc_affordance_planner::cc_affordance_planner Eigen3::Eigen)

# Specify ROS dependencies for the executable
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  geometry_msgs
  control_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  moveit_ros_planning_interface
  moveit_visual_tools
  tf2_eigen
  motion_planning_exp_utils
  cca_ros
  cca_ros_util
  ros_cpp_util
  # Eigen3
)

# Install the executables 
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install other directories
install(DIRECTORY launch queries rviz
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
