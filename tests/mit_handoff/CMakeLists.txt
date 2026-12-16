cmake_minimum_required(VERSION 3.16)
project(mit_handoff_test CXX)
enable_testing()
find_package(b601_description REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(b601_mit_controller REQUIRED)
set(src "${CMAKE_CURRENT_SOURCE_DIR}/../../ros2_ws/src")
# Compile the actual DM plugin against test symbols only. Never link libmotor_abi.
add_executable(handoff test.cpp "${src}/b601_hardware/src/dm_system.cpp")
target_compile_features(handoff PRIVATE cxx_std_17)
target_include_directories(handoff PRIVATE "${src}/b601_hardware/include" ${b601_description_INCLUDE_DIRS})
target_link_libraries(handoff PRIVATE b601_mit_controller::b601_mit_controller
  controller_interface::controller_interface pluginlib::pluginlib realtime_tools::realtime_tools)
add_test(NAME mit_handoff COMMAND handoff
  "${src}/b601_bringup/config/b601_mit_controllers_gravity.yaml")
set_tests_properties(mit_handoff PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_BINARY_DIR}/logs")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME mit_launch COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_launch.py")
add_test(NAME mit_trajectory_join COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_SOURCE_DIR}/test_trajectory_join.py" "$<TARGET_FILE:handoff>"
  "${src}/b601_bringup/config/b601_mit_controllers_gravity.yaml")
set_tests_properties(mit_trajectory_join PROPERTIES ENVIRONMENT
  "ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_BINARY_DIR}/logs;PYTHONDONTWRITEBYTECODE=1")
