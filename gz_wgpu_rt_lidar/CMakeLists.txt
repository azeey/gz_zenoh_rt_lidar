cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(gz_wgpu_rt_lidar)

#============================================================================
# ROS 2 / Ament Dependencies
#============================================================================
find_package(ament_cmake REQUIRED)

find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(gz_common_vendor REQUIRED)
find_package(gz-common REQUIRED COMPONENTS graphics)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz_sensors_vendor REQUIRED)
find_package(gz-sensors REQUIRED)

#============================================================================
# FlatBuffers Setup (Fixed Path Resolution)
#============================================================================
find_package(FlatBuffers REQUIRED)
find_program(FLATC_EXECUTABLE flatc REQUIRED)

# FIX: Correctly resolve the absolute path to the schema in the sibling directory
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
  PATHS /usr/include
  NO_DEFAULT_PATH
)

find_library(ZENOHC_LIBRARY
  NAMES zenohc
  PATHS /lib /usr/lib /lib/x86_64-linux-gnu /usr/lib/x86_64-linux-gnu
  NO_DEFAULT_PATH
)

if(NOT ZENOHC_INCLUDE_DIR OR NOT ZENOHC_LIBRARY)
  message(FATAL_ERROR "Could not find system Zenoh-C headers/library under /usr and /lib")
endif()

message(STATUS "Using Zenoh-C include dir: ${ZENOHC_INCLUDE_DIR}")
message(STATUS "Using Zenoh-C library: ${ZENOHC_LIBRARY}")

#============================================================================
# Hooks
#============================================================================
ament_environment_hooks("hooks/resource_paths.dsv.in")
ament_environment_hooks("hooks/resource_paths.sh")

#============================================================================
# Scene Publisher Library (Producer)
#============================================================================
add_library(wgpu_rt_sensor SHARED
  src/wgpu_sensor.cc
  src/rtsensor.cc
  src/rtmanager.cc
  src/zenoh_publisher.cc 
)

# Fix: Add both the Generated dir AND the FlatBuffers library includes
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

# Fix: Ensure generation happens before compiling the library
add_dependencies(wgpu_rt_sensor flatbuffers_generate_headers)

install(TARGETS wgpu_rt_sensor DESTINATION lib)

#============================================================================
# Testing
#============================================================================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_cpplint
    ament_cmake_copyright
  )
  ament_lint_auto_find_test_dependencies()
endif()

#============================================================================
# Install Steps
#============================================================================
install(DIRECTORY examples/
  DESTINATION share/${PROJECT_NAME}/examples)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

# Install the schema so other packages can find it if needed
install(FILES ${FBS_SCHEMA_FILE}
  DESTINATION share/${PROJECT_NAME}/schema)

ament_package()
