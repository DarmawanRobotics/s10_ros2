cmake_minimum_required(VERSION 3.8)
project(s10_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# velocity_via: topic publishes cmd_vel on the robot's /NAV_CMD (drdds/msg/NavCmd). Off by default:
# the protocol's velocity command needs no drdds build. On: colcon build --cmake-args
# -DWITH_DRDDS=ON, with DEEP_WITH_DRDDS=1 in the environment (it orders the drdds package first).
option(WITH_DRDDS "Build the /NAV_CMD (drdds/msg/NavCmd) velocity path" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(Threads REQUIRED)

# The DEEP Robotics protocol, free of ROS (shared with m20s_ros2: change both).
add_library(deep_protocol STATIC
  src/deep_protocol/charge.cpp
  src/deep_protocol/client.cpp
  src/deep_protocol/control.cpp
  src/deep_protocol/frame.cpp
  src/deep_protocol/messages.cpp
  src/deep_protocol/model.cpp
  src/deep_protocol/motion.cpp
  src/deep_protocol/state.cpp
  src/deep_protocol/transport.cpp)
target_include_directories(deep_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(deep_protocol PUBLIC
  nlohmann_json::nlohmann_json OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
set_target_properties(deep_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(s10_driver_node src/driver_node.cpp)
target_compile_definitions(s10_driver_node PRIVATE DEEP_DEFAULT_MODEL="s10")
target_link_libraries(s10_driver_node deep_protocol)
ament_target_dependencies(s10_driver_node
  rclcpp std_msgs std_srvs geometry_msgs nav_msgs sensor_msgs diagnostic_msgs tf2_ros)
if(WITH_DRDDS)
  find_package(drdds REQUIRED)
  target_compile_definitions(s10_driver_node PRIVATE DEEP_WITH_DRDDS=1)
  ament_target_dependencies(s10_driver_node drdds)
  message(STATUS "s10_driver: velocity_via topic available (drdds)")
endif()

install(TARGETS s10_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_deep_protocol
    test/test_charge.cpp
    test/test_control.cpp
    test/test_frame.cpp
    test/test_messages.cpp
    test/test_motion.cpp
    test/test_client.cpp
    TIMEOUT 120)
  target_link_libraries(test_deep_protocol deep_protocol)

  # The node against the fake robot: driver_node.cpp once more, without its main().
  ament_add_gtest(test_driver_node test/test_driver_node.cpp src/driver_node.cpp TIMEOUT 300)
  target_compile_definitions(test_driver_node PRIVATE
    DEEP_DEFAULT_MODEL="s10" DEEP_DRIVER_NODE_NO_MAIN=1)
  target_link_libraries(test_driver_node deep_protocol)
  ament_target_dependencies(test_driver_node
    rclcpp std_msgs std_srvs geometry_msgs nav_msgs sensor_msgs diagnostic_msgs tf2_ros)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
