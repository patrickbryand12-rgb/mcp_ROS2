cmake_minimum_required(VERSION 3.15)
project(mca_modular CXX)
# NOTE: not tested on this PC (CMake is not installed). build.bat / tests\run_tests.bat are the tested way.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(mca_core STATIC
  src/mca.cpp src/filter.cpp src/optimizer.cpp src/config.cpp
  src/io/sources.cpp src/io/sinks.cpp src/io/scaner_source.cpp)
target_include_directories(mca_core PUBLIC include)

option(MCA_WITH_SCANER "Build the live SCANeR source (needs the SCANeR 1.9 API)" OFF)
set(SCANER_DIR "C:/OKTAL/SCANeRstudio_1.9/APIs" CACHE PATH "SCANeR API directory")
if(MCA_WITH_SCANER)
  target_compile_definitions(mca_core PUBLIC MCA_WITH_SCANER)
  target_include_directories(mca_core PUBLIC ${SCANER_DIR}/include ${SCANER_DIR}/include/ScanerAPI)
  target_link_directories(mca_core PUBLIC ${SCANER_DIR}/lib/x64/vs2013)
  target_link_libraries(mca_core PUBLIC SCANeR_API_C)
endif()

add_executable(motion_interface apps/motion_interface.cpp)
target_link_libraries(motion_interface mca_core)
set_target_properties(motion_interface PROPERTIES OUTPUT_NAME "Motion Interface")
