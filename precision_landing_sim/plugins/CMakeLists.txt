cmake_minimum_required(VERSION 3.16)
project(xb_sim_plugins CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(gz-cmake3 REQUIRED)
gz_find_package(gz-sim8 REQUIRED)
gz_find_package(gz-plugin2 REQUIRED COMPONENTS register)
gz_find_package(gz-transport13 REQUIRED)
gz_find_package(gz-msgs10 REQUIRED)

add_library(RotorGroundEffectPlugin SHARED
  rotor_ground_effect/RotorGroundEffectPlugin.cc
)
target_compile_options(RotorGroundEffectPlugin PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(RotorGroundEffectPlugin PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

add_library(AmbientWindPlugin SHARED
  ambient_wind/AmbientWindPlugin.cc
)
target_compile_options(AmbientWindPlugin PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(AmbientWindPlugin PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)
