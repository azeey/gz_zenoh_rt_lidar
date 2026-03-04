cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(gz_wgpu_rt_lidar)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#============================================================================
# Gazebo Dependencies
#============================================================================
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(gz-common REQUIRED COMPONENTS graphics)
find_package(gz-math REQUIRED)
find_package(gz-sensors REQUIRED)

#============================================================================
# FlatBuffers Setup
#============================================================================
find_package(FlatBuffers REQUIRED)
find_program(FLATC_EXECUTABLE flatc REQUIRED)

get_filename_component(FBS_SCHEMA_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../common/schema/scene.fbs" REALPATH)
set(FBS_GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src")

file(MAKE_DIRECTORY ${FBS_GEN_DIR})

message(STATUS "FlatBuffers Schema: ${FBS_SCHEMA_FILE}")
message(STATUS "FlatBuffers Output: ${FBS_GEN_DIR}")

add_custom_command(
  OUTPUT ${FBS_GEN_DIR}/scene_generated.h
  COMMAND ${FLATC_EXECUTABLE} --cpp --cpp-std c++17 --gen-object-api -o ${FBS_GEN_DIR} ${FBS_SCHEMA_FILE}
  DEPENDS ${FBS_SCHEMA_FILE}
  COMMENT "Generating FlatBuffers C++ headers..."
  VERBATIM
)

# Create a target that ensures generation happens before compilation
add_custom_target(flatbuffers_generate_headers DEPENDS ${FBS_GEN_DIR}/scene_generated.h)

#============================================================================
# Zenoh-C Setup
#============================================================================
find_path(ZENOHC_INCLUDE_DIR
  NAMES zenoh.h zenoh_configure.h
  PATHS /usr/include /usr/local/include /opt/homebrew/include
)

find_library(ZENOHC_LIBRARY
  NAMES zenohc
  PATHS /lib /usr/lib /usr/local/lib /opt/homebrew/lib /lib/x86_64-linux-gnu /usr/lib/x86_64-linux-gnu
)

if(NOT ZENOHC_INCLUDE_DIR OR NOT ZENOHC_LIBRARY)
  message(FATAL_ERROR "Could not find system Zenoh-C headers/library")
endif()

message(STATUS "Using Zenoh-C include dir: ${ZENOHC_INCLUDE_DIR}")
message(STATUS "Using Zenoh-C library: ${ZENOHC_LIBRARY}")

#============================================================================
# Scene Publisher Library (Producer)
#============================================================================
add_library(wgpu_rt_sensor SHARED
  src/wgpu_sensor.cc
  src/rtsensor.cc
  src/rtmanager.cc
  src/zenoh_publisher.cc 
)

target_include_directories(wgpu_rt_sensor PRIVATE
  ${FBS_GEN_DIR}
  ${FlatBuffers_INCLUDE_DIR}
  ${ZENOHC_INCLUDE_DIR}
)

target_link_libraries(wgpu_rt_sensor PUBLIC
  gz-plugin::gz-plugin
  gz-sim::gz-sim
  gz-common::graphics
  gz-math::gz-math
  gz-sensors::gz-sensors
  flatbuffers::flatbuffers
  ${ZENOHC_LIBRARY}
)

# Ensure generation happens before compiling the library
add_dependencies(wgpu_rt_sensor flatbuffers_generate_headers)

#============================================================================
# Install Steps
#============================================================================
include(GNUInstallDirs)

install(TARGETS wgpu_rt_sensor
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(DIRECTORY examples/
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/examples)

# Install the schema so other packages can find it if needed
install(FILES ${FBS_SCHEMA_FILE}
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/schema)

#============================================================================
# Environment Hooks
#============================================================================
configure_file(hooks/resource_paths.dsv.in ${CMAKE_CURRENT_BINARY_DIR}/resource_paths.dsv @ONLY)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/resource_paths.dsv
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/hook)

install(FILES hooks/resource_paths.sh
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/hook)
