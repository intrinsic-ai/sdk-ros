# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.20)
project(aquarium_tests)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ament_cmake REQUIRED)
find_package(aquarium REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
# intrinsic_sdk_cmakeConfig.cmake is not re-entrant; aquarium exports it.
if(NOT intrinsic_sdk_cmake_FOUND)
  find_package(intrinsic_sdk_cmake REQUIRED)
endif()
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Locate camera_service.proto installed by intrinsic_sdk_cmake
set(CAMERA_PROTO_REL
  "protos/intrinsic/perception/proto/v1/camera_service.proto"
)
get_filename_component(INTRINSIC_SDK_CMAKE_SHARE_DIR
  "${intrinsic_sdk_cmake_DIR}" DIRECTORY
)
set(CAMERA_SERVICE_PROTO_PATH
  "${INTRINSIC_SDK_CMAKE_SHARE_DIR}/${CAMERA_PROTO_REL}"
)
if(NOT EXISTS "${CAMERA_SERVICE_PROTO_PATH}")
  message(FATAL_ERROR
    "Could not find ${CAMERA_SERVICE_PROTO_PATH}"
  )
endif()

find_program(AQUARIUM_CLI aquarium
  HINTS "${aquarium_DIR}/../../../bin"
  REQUIRED
)

set(PERCEPTION_GEN_OUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_perception")
file(REMOVE_RECURSE "${PERCEPTION_GEN_OUT_DIR}")

execute_process(
  COMMAND ${Python3_EXECUTABLE}
    "${AQUARIUM_CLI}"
    generate ros
    --service CameraService
    --proto_path "${CAMERA_SERVICE_PROTO_PATH}"
    --output_path "${PERCEPTION_GEN_OUT_DIR}"
    --single_package "${PROJECT_NAME}"
    --target_package demo_camera_driver
    --target_node camera_driver_node
  RESULT_VARIABLE GEN_RESULT
  OUTPUT_VARIABLE GEN_OUT
  ERROR_VARIABLE GEN_ERR
)
if(NOT GEN_RESULT EQUAL 0)
  message(STATUS "Generator stdout: ${GEN_OUT}")
  message(STATUS "Generator stderr: ${GEN_ERR}")
  message(
    FATAL_ERROR "Failed to generate perception ROS interfaces for testing"
  )
endif()

set(PERCEPTION_BASE_DIR "${PERCEPTION_GEN_OUT_DIR}/${PROJECT_NAME}")
file(GLOB PERCEPTION_MSG_FILES "${PERCEPTION_BASE_DIR}/msg/*.msg")
file(GLOB PERCEPTION_SRV_FILES "${PERCEPTION_BASE_DIR}/srv/*.srv")
set(PERCEPTION_ROSIDL_FILES)
foreach(idl_file ${PERCEPTION_MSG_FILES} ${PERCEPTION_SRV_FILES})
  file(RELATIVE_PATH rel_path "${PERCEPTION_BASE_DIR}" "${idl_file}")
  list(APPEND PERCEPTION_ROSIDL_FILES "${PERCEPTION_BASE_DIR}:${rel_path}")
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TestCameraConfig.msg"
  "msg/TestStorageLocation.msg"
  "msg/TestSensorImage.msg"
  "msg/TestCaptureResult.msg"
  "srv/TestCapture.srv"
  ${PERCEPTION_ROSIDL_FILES}
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rmw REQUIRED)

  rosidl_get_typesupport_target(cpp_typesupport_target
    ${PROJECT_NAME} rosidl_typesupport_cpp
  )
  rosidl_get_typesupport_target(c_typesupport_target
    ${PROJECT_NAME} rosidl_typesupport_c
  )

  ament_add_gtest(test_perception_serialization
    test/test_perception_serialization.cpp
  )
  target_include_directories(test_perception_serialization PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/test
  )
  protobuf_generate(
    TARGET test_perception_serialization
    PROTOS test/test_perception_messages.proto
  )
  target_link_libraries(test_perception_serialization
    aquarium::aquarium_gateway_serialization
    rclcpp::rclcpp
    rmw::rmw
    intrinsic_sdk_cmake::intrinsic_sdk_cmake
    ${cpp_typesupport_target}
    ${c_typesupport_target}
    ${builtin_interfaces_TARGETS}
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
  )

  install(FILES
    test/dummy_camera_server.py
    test/test_complex_types.yaml
    DESTINATION share/${PROJECT_NAME}/test
  )

  add_launch_test(test/test_complex_types.py
    TARGET test_complex_types
    TIMEOUT 120
  )
  set_tests_properties(
    test_complex_types
    PROPERTIES RUN_SERIAL TRUE
  )
endif()

ament_package()
