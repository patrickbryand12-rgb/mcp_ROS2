cmake_minimum_required(VERSION 3.15)
project(mca_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)

add_library(mca_core STATIC
  src/mca.cpp src/filter.cpp src/optimizer.cpp src/config.cpp
  src/io/sources.cpp src/io/sinks.cpp src/io/scaner_source.cpp)
target_include_directories(mca_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(motion_interface apps/motion_interface.cpp)
target_link_libraries(motion_interface mca_core)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS mca_core EXPORT export_mca_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS motion_interface DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_mca_core HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
