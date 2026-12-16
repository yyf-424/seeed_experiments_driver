// SPDX-License-Identifier: MIT

#include <moveit/moveit_cpp/moveit_cpp.h>
#include <rcutils/shared_library.h>

#include <dlfcn.h>
#include <string_view>

rcutils_ret_t rcutils_load_shared_library(
  rcutils_shared_library_t * library, const char * filename, rcutils_allocator_t allocator)
{
  using LoadLibrary = decltype(&rcutils_load_shared_library);
  static const auto load_library =
    reinterpret_cast<LoadLibrary>(dlsym(RTLD_NEXT, "rcutils_load_shared_library"));

  const auto result = load_library(library, filename, allocator);
  if (result == RCUTILS_RET_OK) {
    const std::string_view path(filename);
    const auto basename = path.substr(path.find_last_of('/') + 1);
    if (basename == "libmoveit_simple_controller_manager.so" ||
      basename == "libmoveit_move_group_default_capabilities.so")
    {
      // ROS still owns weak references to action and service control blocks after pluginlib
      // releases these plugins. Their deleter code must remain mapped until the nodes are gone.
      if (auto * handle = dlopen(filename, RTLD_LAZY | RTLD_NOLOAD | RTLD_NODELETE)) {
        dlclose(handle);
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("b601_moveit_config"),
          "Could not retain %s through shutdown: %s", filename, dlerror());
      }
    }
  }
  return result;
}

moveit_cpp::MoveItCpp::~MoveItCpp()
{
  RCLCPP_INFO(rclcpp::get_logger("moveit.ros_planning_interface.moveit_cpp"), "Deleting MoveItCpp");
  // Keep the scene monitor's kinematics loader alive until its dependents release the robot model.
  // Release order follows the lifetime fix in https://github.com/moveit/moveit2/pull/2001.
  trajectory_execution_manager_.reset();
  planning_pipelines_.clear();
  robot_model_.reset();
  planning_scene_monitor_.reset();
}
