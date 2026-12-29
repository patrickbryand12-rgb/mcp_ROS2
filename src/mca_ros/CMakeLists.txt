cmake_minimum_required(VERSION 3.15)
project(mca_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mca_msgs REQUIRED)
find_package(mca_core REQUIRED)

add_executable(mca_node src/mca_node.cpp)
ament_target_dependencies(mca_node rclcpp geometry_msgs mca_msgs mca_core)

add_executable(mca_shm_bridge src/mca_shm_bridge.cpp)
ament_target_dependencies(mca_shm_bridge rclcpp geometry_msgs mca_core)

install(TARGETS mca_node mca_shm_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
