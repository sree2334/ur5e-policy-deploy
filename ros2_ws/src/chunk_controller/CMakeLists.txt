cmake_minimum_required(VERSION 3.16)
project(chunk_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(trajectory_msgs REQUIRED)

# chunk_core is plain CMake with no ROS dependency; build it in-tree and link it statically.
set(CHUNK_CORE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../chunk_core chunk_core EXCLUDE_FROM_ALL)

add_library(chunk_controller SHARED src/chunk_controller.cpp)
target_include_directories(chunk_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/chunk_controller>)
target_link_libraries(chunk_controller PUBLIC
  chunk_core
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${trajectory_msgs_TARGETS})
target_compile_options(chunk_controller PRIVATE -Wall -Wextra -Wpedantic)
pluginlib_export_plugin_description_file(controller_interface chunk_controller.xml)

install(TARGETS chunk_controller LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/chunk_controller)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gmock(test_load_chunk_controller test/test_load_chunk_controller.cpp)
  target_link_libraries(test_load_chunk_controller
    controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets)

  ament_add_gmock(test_chunk_controller test/test_chunk_controller.cpp)
  target_link_libraries(test_chunk_controller chunk_controller)

  find_package(sensor_msgs REQUIRED)
  ament_add_gmock(test_chunk_controller_cm test/test_chunk_controller_cm.cpp TIMEOUT 60)
  target_link_libraries(test_chunk_controller_cm
    controller_manager::controller_manager
    ${sensor_msgs_TARGETS}
    ${trajectory_msgs_TARGETS})
endif()

ament_export_include_directories(include/chunk_controller)
ament_export_libraries(chunk_controller)
ament_export_dependencies(controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle trajectory_msgs)
ament_package()
