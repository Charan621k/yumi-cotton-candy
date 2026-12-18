cmake_minimum_required(VERSION 3.16)
project(yumi_candy_task)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(candy_task src/candy_task.cpp)
target_include_directories(candy_task PRIVATE include)
ament_target_dependencies(candy_task
  rclcpp moveit_ros_planning_interface moveit_msgs geometry_msgs shape_msgs visualization_msgs)

install(TARGETS candy_task DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
