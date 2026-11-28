cmake_minimum_required(VERSION 3.16)
project(b601_moveit_config LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning 2.5.10 EXACT QUIET)

if(moveit_ros_planning_FOUND)
  add_library(b601_moveit_humble_shutdown SHARED
    src/moveit_shutdown.cpp
  )
  target_compile_features(b601_moveit_humble_shutdown PRIVATE cxx_std_17)
  target_link_libraries(b601_moveit_humble_shutdown PRIVATE
    moveit_ros_planning::moveit_cpp
    ${CMAKE_DL_LIBS}
  )
  install(TARGETS b601_moveit_humble_shutdown LIBRARY DESTINATION lib/${PROJECT_NAME})
endif()

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
