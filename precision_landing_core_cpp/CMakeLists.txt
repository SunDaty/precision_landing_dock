cmake_minimum_required(VERSION 3.16)
project(precision_landing_core_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

option(ENABLE_GZ_CAMERA "Build optional Gazebo Harmonic gz-transport13 camera source" ON)
option(BUILD_TESTS "Build C++ unit tests" ON)
option(BUILD_DEFAULT_VERSION "Build versions/cpp_precland_v1 as part of superbuild" ON)
option(BUILD_MPC_VERSION "Build versions/cpp_mpc_v1 as part of superbuild" ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Network)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco videoio imgcodecs highgui)
find_package(yaml-cpp REQUIRED)
find_package(Mavlink REQUIRED)
find_package(Threads REQUIRED)

set(XB_CORE_SOURCES
  include/xb_precland/mavlink_udp_client.hpp
  src/config_types.cpp
  src/aruco_estimator.cpp
  src/opencv_camera_source.cpp
  src/mavlink_udp_client.cpp
)

if(ENABLE_GZ_CAMERA)
  find_package(gz-cmake3 REQUIRED)
  gz_find_package(gz-transport13 REQUIRED)
  gz_find_package(gz-msgs10 REQUIRED)
  list(APPEND XB_CORE_SOURCES
    src/gz_camera_source.cpp
    src/gz_image_publisher.cpp
  )
endif()

add_library(xb_precland_core STATIC ${XB_CORE_SOURCES})

target_include_directories(xb_precland_core
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(xb_precland_core
  PUBLIC
    Qt${QT_VERSION_MAJOR}::Core
    Qt${QT_VERSION_MAJOR}::Network
    ${OpenCV_LIBS}
    yaml-cpp
    Mavlink::Mavlink
    Threads::Threads
)

if(ENABLE_GZ_CAMERA)
  target_compile_definitions(xb_precland_core PUBLIC XB_HAS_GZ_CAMERA=1)
  target_link_libraries(xb_precland_core
    PUBLIC
      gz-transport13::gz-transport13
      gz-msgs10::gz-msgs10
  )
endif()

target_compile_options(xb_precland_core PRIVATE -Wall -Wextra)

if(BUILD_DEFAULT_VERSION)
  add_subdirectory(versions/cpp_precland_v1)
endif()

if(BUILD_MPC_VERSION)
  add_subdirectory(versions/cpp_mpc_v1)
endif()

if(BUILD_TESTS)
  enable_testing()
  add_executable(test_cpp_core tests/test_cpp_core.cpp)
  target_link_libraries(test_cpp_core PRIVATE xb_precland_core)
  target_compile_definitions(test_cpp_core PRIVATE
    XB_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
  )
  target_compile_options(test_cpp_core PRIVATE -Wall -Wextra)
  add_test(NAME test_cpp_core COMMAND test_cpp_core)

  if(BUILD_MPC_VERSION)
    add_executable(test_mpc_controller tests/test_mpc_controller.cpp)
    target_link_libraries(test_mpc_controller PRIVATE xb_mpc_v1_lib)
    target_compile_options(test_mpc_controller PRIVATE -Wall -Wextra)
    add_test(NAME test_mpc_controller COMMAND test_mpc_controller)
  endif()
endif()
