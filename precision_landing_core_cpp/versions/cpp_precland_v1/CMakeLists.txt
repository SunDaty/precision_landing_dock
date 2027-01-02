cmake_minimum_required(VERSION 3.16)
project(xb_ctrl_precland_v1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

option(ENABLE_GZ_CAMERA "Build optional Gazebo Harmonic gz-transport13 camera source" ON)

if(NOT TARGET xb_precland_core)
  set(XB_CORE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "Path to precision_landing_core_cpp")
  set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_DEFAULT_VERSION OFF CACHE BOOL "" FORCE)
  if(ENABLE_GZ_CAMERA)
    find_package(gz-cmake3 REQUIRED)
    gz_find_package(gz-transport13 REQUIRED)
    gz_find_package(gz-msgs10 REQUIRED)
  endif()
  add_subdirectory("${XB_CORE_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/xb_core_build")
endif()

add_executable(xb_ctrl_precland_v1 src/main.cpp)
target_link_libraries(xb_ctrl_precland_v1 PRIVATE xb_precland_core)
target_compile_options(xb_ctrl_precland_v1 PRIVATE -Wall -Wextra)
