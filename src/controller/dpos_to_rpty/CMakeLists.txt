cmake_minimum_required(VERSION 3.16)          # Ubuntu 20.04 / Foxy ships CMake 3.16
project(dpos_to_rpty)

set(CMAKE_CXX_STANDARD 17)                    # Foxy toolchain (GCC 9)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(magisros_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# header-only library: maths headers need only Eigen; ros_common / odometry_tracker
# also need rclcpp, so only ROS nodes include those
add_library(controller_core INTERFACE)
target_include_directories(controller_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(controller_core INTERFACE Eigen3::Eigen)

add_executable(position_controller_node src/position_controller_node.cpp)
target_link_libraries(position_controller_node controller_core)
ament_target_dependencies(position_controller_node
  rclcpp rcl_interfaces geometry_msgs nav_msgs trajectory_msgs)

add_executable(stick_commander_node src/stick_commander_node.cpp)
target_link_libraries(stick_commander_node controller_core)
ament_target_dependencies(stick_commander_node
  rclcpp rcl_interfaces geometry_msgs nav_msgs trajectory_msgs magisros_msgs)

install(TARGETS position_controller_node stick_commander_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/send_setpoint.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_position_controller test/test_position_controller.cpp)
  target_link_libraries(test_position_controller controller_core)
  ament_add_gtest(test_attitude_to_sticks test/test_attitude_to_sticks.cpp)
  target_link_libraries(test_attitude_to_sticks controller_core)
  ament_add_gtest(test_acceleration_estimator test/test_acceleration_estimator.cpp)
  target_link_libraries(test_acceleration_estimator controller_core)
endif()

install(PROGRAMS scripts/send_setpoint.py DESTINATION lib/${PROJECT_NAME})

ament_package()
