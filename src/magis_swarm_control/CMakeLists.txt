cmake_minimum_required(VERSION 3.8)
project(magis_swarm_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

include_directories(include)

# ---------------------------------------------------------------------------------------------
# magis_swarm_core: everything except ros/. Plain C++17 + Eigen, it must NOT touch ROS.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE CORE_SRC CONFIGURE_DEPENDS
  src/utils/*.cpp src/mission/*.cpp src/high_level_controller/*.cpp
  src/low_level_controller/*.cpp src/safety/*.cpp)
file(GLOB_RECURSE CORE_FILES CONFIGURE_DEPENDS
  include/magis_swarm_control/utils/* include/magis_swarm_control/mission/*
  include/magis_swarm_control/high_level_controller/* include/magis_swarm_control/low_level_controller/*
  include/magis_swarm_control/safety/* ${CORE_SRC})
foreach(f ${CORE_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|std_srvs|nav_msgs|geometry_msgs|magisros_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include outside ros/: ${f}: ${ros_include}")
  endif()
endforeach()

if(CORE_SRC)
  add_library(magis_swarm_core STATIC ${CORE_SRC})
  target_include_directories(magis_swarm_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(magis_swarm_core PUBLIC Threads::Threads)
  set_target_properties(magis_swarm_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

# ---------------------------------------------------------------------------------------------
# magis_swarm_ros + the node. They appear once ros/ has sources (step S3).
# ---------------------------------------------------------------------------------------------
file(GLOB ROS_SRC CONFIGURE_DEPENDS src/ros/*.cpp)
if(ROS_SRC AND TARGET magis_swarm_core AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp)
  find_package(rclcpp REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(magisros_msgs REQUIRED)
  find_package(ament_index_cpp REQUIRED)

  add_library(magis_swarm_ros STATIC ${ROS_SRC})
  target_link_libraries(magis_swarm_ros PUBLIC magis_swarm_core)
  ament_target_dependencies(magis_swarm_ros PUBLIC rclcpp nav_msgs geometry_msgs std_msgs std_srvs
    magisros_msgs ament_index_cpp)

  add_executable(swarm_control_node src/main.cpp)
  target_link_libraries(swarm_control_node magis_swarm_ros)
  install(TARGETS swarm_control_node DESTINATION lib/${PROJECT_NAME})
endif()

# tests (gtest, no ROS): the geometry of the camera view force field
if(BUILD_TESTING AND TARGET magis_swarm_core)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(camera_view_test test/camera_view_test.cpp)
  target_link_libraries(camera_view_test magis_swarm_core)
  ament_add_gtest(yaw_lock_test test/yaw_lock_test.cpp)
  target_link_libraries(yaw_lock_test magis_swarm_core)
  ament_add_gtest(fault_hold_test test/fault_hold_test.cpp)
  target_link_libraries(fault_hold_test magis_swarm_core)
  ament_add_gtest(start_spread_test test/start_spread_test.cpp)
  target_link_libraries(start_spread_test magis_swarm_core)
  ament_add_gtest(view_fit_test test/view_fit_test.cpp)
  target_link_libraries(view_fit_test magis_swarm_core)
  ament_add_gtest(formation_settle_test test/formation_settle_test.cpp)
  target_link_libraries(formation_settle_test magis_swarm_core)
  ament_add_gtest(retreat_test test/retreat_test.cpp)
  target_link_libraries(retreat_test magis_swarm_core)
  ament_add_gtest(solo_wave_test test/solo_wave_test.cpp)
  target_link_libraries(solo_wave_test magis_swarm_core)
  ament_add_gtest(recovery_test test/recovery_test.cpp)
  target_link_libraries(recovery_test magis_swarm_core)
  ament_add_gtest(out_of_view_test test/out_of_view_test.cpp)
  target_link_libraries(out_of_view_test magis_swarm_core)
  ament_add_gtest(takeoff_stagger_test test/takeoff_stagger_test.cpp)
  target_link_libraries(takeoff_stagger_test magis_swarm_core)
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
