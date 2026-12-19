cmake_minimum_required(VERSION 3.16)
project(esplego_tracking CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# the firmware's pure-C++ tracking library, compiled as is (no Arduino parts)
set(TRACKING_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../train-tracker/lib/tracking)
file(GLOB TRACKING_SOURCES ${TRACKING_DIR}/*.cpp)
# ... and the map from a photo (host only, not in the firmware)
set(PHOTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../train-tracker/lib/photo)
file(GLOB PHOTO_SOURCES ${PHOTO_DIR}/*.cpp)

add_library(esplego_tracking SHARED esplego_c.cpp ${TRACKING_SOURCES} ${PHOTO_SOURCES})
target_include_directories(esplego_tracking PRIVATE ${TRACKING_DIR} ${PHOTO_DIR})
target_compile_options(esplego_tracking PRIVATE -Wall -Wextra)
if(UNIX AND NOT APPLE)
  # no libstdc++ version dependency on the runtime image
  target_link_options(esplego_tracking PRIVATE -static-libstdc++ -static-libgcc)
endif()

# the reference replay without the C ABI (golden files for the tests)
add_executable(replay_dump tools/replay_dump.cpp ${TRACKING_SOURCES})
target_include_directories(replay_dump PRIVATE ${TRACKING_DIR})
