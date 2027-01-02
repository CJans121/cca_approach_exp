cmake_minimum_required(VERSION 3.8)
project(cca_approach_demo)

# Set C++ standard to 20
set(CMAKE_CXX_STANDARD 20)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(cca_ros REQUIRED)
find_package(cca_ros_behavior REQUIRED)
find_package(cca_ros_behavior_util REQUIRED)
find_package(tf2_ros REQUIRED)
# Only for the demo node. Without them, exp_planning_times is still built.
find_package(nrg_utility_behaviors QUIET)
find_package(spot_behaviors QUIET)

# Non-ROS packages
find_package(cc_affordance_planner REQUIRED)
find_package(affordance_util REQUIRED)

# Specify include directories
include_directories(
  include
)

# Add library
add_library(${PROJECT_NAME} 
	src/${PROJECT_NAME}/demo_task_to_req.cpp)

# Link the library against external libraries
target_link_libraries(${PROJECT_NAME} affordance_util::affordance_util cc_affordance_planner::cc_affordance_planner Eigen3::Eigen)

# Specify ROS dependencies for the library
ament_target_dependencies(${PROJECT_NAME} rclcpp behaviortree_cpp cca_ros cca_ros_behavior_util tf2_ros)

# Specify the executables
add_executable(exp_planning_times src/exp_planning_times.cpp)

# Specify ROS dependencies for the executable
ament_target_dependencies(exp_planning_times rclcpp cca_ros)

# Link the executable against this project's library
target_link_libraries(exp_planning_times affordance_util::affordance_util cc_affordance_planner::cc_affordance_planner)

# Export the library target for visibility to other ROS packages
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)

# Install the 'include' directory
install(DIRECTORY include/
  DESTINATION include
)

# Install the library and its headers
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME} # Export for visibility with other CMake packages
  ARCHIVE DESTINATION lib  # Static library installation path
  LIBRARY DESTINATION lib  # Dynamic library installation path
  RUNTIME DESTINATION bin  # Executable installation path
  INCLUDES DESTINATION include # Header files
)

# The demo node
if(nrg_utility_behaviors_FOUND AND spot_behaviors_FOUND)
  add_executable(${PROJECT_NAME}_node src/${PROJECT_NAME}_node.cpp)
  ament_target_dependencies(${PROJECT_NAME}_node rclcpp behaviortree_cpp cca_ros_behavior cca_ros_behavior_util nrg_utility_behaviors spot_behaviors)
  target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})
  install(TARGETS ${PROJECT_NAME}_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING "nrg_utility_behaviors or spot_behaviors not found: not building ${PROJECT_NAME}_node")
endif()

# Install the executables 

install(TARGETS exp_planning_times
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install other directories
install(DIRECTORY launch tree
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
