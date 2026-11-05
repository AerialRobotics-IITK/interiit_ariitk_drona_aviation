cmake_minimum_required(VERSION 3.16)          # Ubuntu 20.04 / Foxy ships CMake 3.16
project(dpos_to_rpy)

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

# header-only maths library (no ROS)
add_library(se3_controller_core INTERFACE)
target_include_directories(se3_controller_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(se3_controller_core INTERFACE Eigen3::Eigen)

add_executable(se3_controller_node src/se3_controller_node.cpp)
target_link_libraries(se3_controller_node se3_controller_core)
ament_target_dependencies(se3_controller_node
  rclcpp rcl_interfaces geometry_msgs nav_msgs trajectory_msgs)

add_executable(pluto_stick_adapter_node src/pluto_stick_adapter_node.cpp)
target_link_libraries(pluto_stick_adapter_node se3_controller_core)
ament_target_dependencies(pluto_stick_adapter_node
  rclcpp rcl_interfaces geometry_msgs nav_msgs trajectory_msgs magisros_msgs)

install(TARGETS se3_controller_node pluto_stick_adapter_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/fixed_setpoint.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_se3_controller test/test_se3_controller.cpp)
  target_link_libraries(test_se3_controller se3_controller_core)
  ament_add_gtest(test_stick_mapping test/test_stick_mapping.cpp)
  target_link_libraries(test_stick_mapping se3_controller_core)
endif()

ament_package()
