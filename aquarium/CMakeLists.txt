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
project(aquarium)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(backward_ros REQUIRED)
find_package(intrinsic_sdk_cmake REQUIRED)
find_package(rcl_action REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(type_description_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(zenoh_cpp_vendor REQUIRED)
find_package(zenohc REQUIRED)
find_package(zenohcxx REQUIRED)

# Serialization library
add_library(aquarium_gateway_serialization STATIC
  src/gateway/serialization.cpp
)
target_include_directories(aquarium_gateway_serialization PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(aquarium_gateway_serialization
  PUBLIC
  ${type_description_interfaces_TARGETS}
  intrinsic_sdk_cmake::intrinsic_sdk_cmake
)

# Gateway core library
add_library(aquarium_gateway_core STATIC
  src/gateway/aquarium_gateway.cpp
)
target_include_directories(aquarium_gateway_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(aquarium_gateway_core
  PUBLIC
  aquarium_gateway_serialization
  rclcpp::rclcpp
  rcl_action::rcl_action
  rclcpp_action::rclcpp_action
  yaml-cpp
  zenohcxx::zenohc
  intrinsic_sdk_cmake::intrinsic_sdk_cmake
  ${CMAKE_DL_LIBS}
)

# Gateway executable
add_executable(aquarium_gateway
  src/gateway/main.cpp
)
target_include_directories(aquarium_gateway PRIVATE
  ${backward_ros_INCLUDE_DIRS}
)
target_link_libraries(aquarium_gateway
  aquarium_gateway_core
  ${backward_ros_LIBRARIES}
)

# Setup assistant TUI executable
add_executable(aquarium_setup_assistant
  src/setup_assistant/aquarium_setup_assistant_node.cpp
  src/setup_assistant/terminal_ui.cpp
  src/setup_assistant/config_writer.cpp
)
target_include_directories(aquarium_setup_assistant PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(aquarium_setup_assistant
  aquarium_gateway_serialization
  rclcpp::rclcpp
  rcl_action::rcl_action
  rclcpp_action::rclcpp_action
  ${type_description_interfaces_TARGETS}
  ament_index_cpp::ament_index_cpp
  zenohcxx::zenohc
  yaml-cpp
)

# Python CLI package and executable wrappers
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/aquarium
  DESTINATION bin
)
install(PROGRAMS
  scripts/aquarium
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # Tests requiring generated ROS interfaces live in sibling package
  # aquarium_tests.
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rmw REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)

  ament_add_gtest(test_serialization
    test/test_serialization.cpp
  )
  target_include_directories(test_serialization PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/test
  )
  protobuf_generate(
    TARGET test_serialization
    PROTOS test/test_messages.proto
  )
  target_link_libraries(test_serialization
    aquarium_gateway_serialization
    rclcpp::rclcpp
    rmw::rmw
    intrinsic_sdk_cmake::intrinsic_sdk_cmake
    sensor_msgs::sensor_msgs__rosidl_generator_c
    sensor_msgs::sensor_msgs__rosidl_typesupport_c
    ${sensor_msgs_TARGETS}
    geometry_msgs::geometry_msgs__rosidl_generator_c
    geometry_msgs::geometry_msgs__rosidl_typesupport_c
    ${geometry_msgs_TARGETS}
    tf2_msgs::tf2_msgs__rosidl_generator_c
    tf2_msgs::tf2_msgs__rosidl_typesupport_c
    ${tf2_msgs_TARGETS}
    nav_msgs::nav_msgs__rosidl_generator_c
    nav_msgs::nav_msgs__rosidl_typesupport_c
    ${nav_msgs_TARGETS}
  )

  ament_add_gtest(test_action_gateway
    test/test_action_gateway.cpp
  )
  target_include_directories(test_action_gateway PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}/test
  )
  target_link_libraries(test_action_gateway
    aquarium_gateway_core
    aquarium_gateway_serialization
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rcl_action::rcl_action
    rmw::rmw
    intrinsic_sdk_cmake::intrinsic_sdk_cmake
    control_msgs::control_msgs__rosidl_generator_c
    control_msgs::control_msgs__rosidl_typesupport_c
    ${control_msgs_TARGETS}
    sensor_msgs::sensor_msgs__rosidl_generator_c
    sensor_msgs::sensor_msgs__rosidl_typesupport_c
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(test_terminal_ui
    test/test_terminal_ui.cpp
    src/setup_assistant/terminal_ui.cpp
    src/setup_assistant/config_writer.cpp
  )
  target_include_directories(test_terminal_ui PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_terminal_ui
    rclcpp::rclcpp
    ${type_description_interfaces_TARGETS}
    ament_index_cpp::ament_index_cpp
    zenohcxx::zenohc
    yaml-cpp
  )

  ament_add_pytest_test(test_targets test/test_targets.py)

  ament_add_gtest_executable(test_live_introspection
    test/test_live_introspection.cpp
    src/setup_assistant/terminal_ui.cpp
    SKIP_LINKING_MAIN_LIBRARIES
  )
  if(TARGET test_live_introspection)
    target_include_directories(test_live_introspection PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_link_libraries(test_live_introspection
      aquarium_gateway_serialization
      rclcpp::rclcpp
      ${type_description_interfaces_TARGETS}
      ament_index_cpp::ament_index_cpp
      zenohcxx::zenohc
    )
    install(TARGETS test_live_introspection
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()

  install(FILES
    test/dummy_grpc_server.py
    test/test_aquarium_add_two_ints.yaml
    test/test_aquarium_chatter.yaml
    test/test_aquarium_parallel_gripper_command.yaml
    test/test_selection.yaml
    DESTINATION share/${PROJECT_NAME}/test
  )

  add_launch_test(test/test_add_two_ints_skill.py
    TARGET test_add_two_ints_skill
    TIMEOUT 120
  )
  add_launch_test(test/test_topic_subscription_skill.py
    TARGET test_topic_subscription_skill
    TIMEOUT 120
  )
  add_launch_test(test/test_live_introspection.launch.py
    TARGET test_live_introspection_launch
    TIMEOUT 60
  )
  add_launch_test(test/test_assistant_run.py
    TARGET test_assistant_run
    TIMEOUT 60
  )
  add_launch_test(test/test_add_two_ints_node.py
    TARGET test_add_two_ints_node
    TIMEOUT 60
  )
  set_tests_properties(
    test_add_two_ints_skill
    test_topic_subscription_skill
    test_live_introspection_launch
    test_assistant_run
    test_add_two_ints_node
    PROPERTIES RUN_SERIAL TRUE
  )
endif()

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  aquarium_gateway_serialization
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  aquarium_gateway
  aquarium_setup_assistant
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(type_description_interfaces intrinsic_sdk_cmake)

install(DIRECTORY
  examples
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  LICENSE
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
