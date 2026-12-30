cmake_minimum_required(VERSION 3.8)
project(fr_robot_driver)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(fr_client_library REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/command_worker.cpp
  src/emergency_link.cpp
  src/fk_checker.cpp
  src/fr_robot_hardware_interface.cpp
  src/gripper_slot.cpp
  src/instant_worker.cpp
  src/state_receiver.cpp
  src/state_snapshot.cpp
  src/status_reporter.cpp)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    fr_client_library::fr_client_library
    hardware_interface::hardware_interface
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rclcpp_lifecycle::rclcpp_lifecycle
    ${control_msgs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
  PRIVATE
    kdl_parser::kdl_parser
    pluginlib::pluginlib)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

# A new ROS process on this host can stop everything a running one publishes for 333 ms, fixed in
# Fast DDS 3.2.6 (eProsima/Fast-DDS#6535). A peer may only count as silent after longer than that.
# The package is called fastrtps up to 2.x, the series of Jazzy.
find_package(fastrtps QUIET)
if(fastrtps_FOUND AND fastrtps_VERSION VERSION_LESS 3.2.6)
  set(emergency_peer_timeout_ms 400)
else()
  set(emergency_peer_timeout_ms 200)
endif()
message(STATUS "Linked emergency stop: peer timeout ${emergency_peer_timeout_ms} ms")
target_compile_definitions(${PROJECT_NAME}
  PRIVATE EMERGENCY_PEER_TIMEOUT_MS=${emergency_peer_timeout_ms})
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror)

pluginlib_export_plugin_description_file(hardware_interface fr_robot_driver.xml)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(
  DIRECTORY config launch rviz urdf
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(lifecycle_msgs REQUIRED)

  foreach(t test_primitives test_driver_servo_and_faults test_driver_gripper_and_status)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t}
      ${PROJECT_NAME}
      fr_client_library::fr_fake_controller
      ${lifecycle_msgs_TARGETS})
    target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endforeach()
  target_link_libraries(test_primitives ament_index_cpp::ament_index_cpp)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_dual_fr_cell_launch test/test_dual_fr_cell_launch.py)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  control_msgs
  diagnostic_msgs
  fr_client_library
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  std_msgs
  std_srvs)
ament_package()
