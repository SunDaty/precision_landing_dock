cmake_minimum_required(VERSION 3.16)
project(xb_ctrl_cpp_mpc_v1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

option(ENABLE_GZ_CAMERA "Build optional Gazebo Harmonic gz-transport13 camera source" ON)

find_package(Eigen3 REQUIRED)

if(NOT TARGET xb_precland_core)
  set(XB_CORE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "Path to precision_landing_core_cpp")
  set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_DEFAULT_VERSION OFF CACHE BOOL "" FORCE)
  set(BUILD_MPC_VERSION OFF CACHE BOOL "" FORCE)
  if(ENABLE_GZ_CAMERA)
    find_package(gz-cmake3 REQUIRED)
    gz_find_package(gz-transport13 REQUIRED)
    gz_find_package(gz-msgs10 REQUIRED)
  endif()
  add_subdirectory("${XB_CORE_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/xb_core_build")
endif()

add_library(xb_mpc_v1_lib STATIC
  src/mpc_config.cpp
  src/state_observer.cpp
  src/mpc_solver.cpp
  src/landing_fsm.cpp
)
target_include_directories(xb_mpc_v1_lib PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(xb_mpc_v1_lib PUBLIC xb_precland_core Eigen3::Eigen)
target_compile_options(xb_mpc_v1_lib PRIVATE -Wall -Wextra -O2)

add_executable(xb_ctrl_cpp_mpc_v1 src/main.cpp)
target_link_libraries(xb_ctrl_cpp_mpc_v1 PRIVATE xb_mpc_v1_lib)
target_compile_definitions(xb_ctrl_cpp_mpc_v1 PRIVATE
  XB_MPC_DEFAULT_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mpc_params.yaml"
)
target_compile_options(xb_ctrl_cpp_mpc_v1 PRIVATE -Wall -Wextra -O2)
