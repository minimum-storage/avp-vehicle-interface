cmake_minimum_required(VERSION 3.16)
project(avp_vehicle_interface CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(autoware_control_msgs REQUIRED)
find_package(autoware_vehicle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(avp_can_protocol REQUIRED)

add_executable(vehicle_interface_node src/vehicle_interface_node.cpp)
target_include_directories(vehicle_interface_node PRIVATE include)
target_link_libraries(vehicle_interface_node
  rclcpp::rclcpp
  ${autoware_control_msgs_TARGETS}
  ${autoware_vehicle_msgs_TARGETS}
  avp_can_protocol::avp_can_protocol)

add_executable(mock_vehicle_node src/mock_vehicle_node.cpp)
target_link_libraries(mock_vehicle_node
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2_ros::tf2_ros
  avp_can_protocol::avp_can_protocol)

install(TARGETS vehicle_interface_node mock_vehicle_node
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/demo_drive.py scripts/setup_vcan.sh
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gear_logic test/test_gear_logic.cpp)
  target_include_directories(test_gear_logic PRIVATE include)
  target_link_libraries(test_gear_logic
    ${autoware_vehicle_msgs_TARGETS}
    avp_can_protocol::avp_can_protocol)
endif()

ament_package()
