cmake_minimum_required(VERSION 3.8)
project(my_robot_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)

# test_single_joint - 这个文件存在
add_executable(test_single_joint src/test_single_joint.cpp)
ament_target_dependencies(test_single_joint
  rclcpp
  moveit_ros_planning_interface
)

# 安装
install(TARGETS 
  test_single_joint
  DESTINATION lib/${PROJECT_NAME})

# 如果有 launch 文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()

# 安装Python脚本
install(PROGRAMS
  scripts/moveit2_python_control.py
  DESTINATION lib/${PROJECT_NAME}
)
