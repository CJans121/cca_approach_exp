# Unit Testing with GTest in this Package

This is a quick reference on how unit testing is implemented in this package using Google Test (GTest) with ROS 2.

## CMakeLists.txt Additions
```CMake
find_package(ament_cmake_gtest REQUIRED)
ament_add_gtest(${PROJECT_NAME}_test test/${PROJECT_NAME}/${PROJECT_NAME}_test.cpp)
target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
```

## Building and Running Tests
```bash
colcon build --packages-select motion_planning_exp_utils # build the package including the test target
colcon test --packages-select motion_planning_exp_utils # run the test
```

## Viewing Results
Results are available in the workspace build folder:
```bash
cat build/motion_planning_exp_utils/test_results/motion_planning_exp_utils/motion_planning_exp_utils_test.gtest.xml
```

