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
find_package(magis_swarm_common REQUIRED)
find_package(magis_low_level REQUIRED)
find_package(magis_safety REQUIRED)

include_directories(include)

# ---------------------------------------------------------------------------------------------
# magis_swarm_core: the mission state machine and the high level (formations, waves). Plain C++17 + Eigen, it must NOT touch ROS.
# Its building blocks are the packages magis_swarm_common, magis_low_level and magis_safety.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE CORE_SRC CONFIGURE_DEPENDS src/mission/*.cpp src/high_level_controller/*.cpp)
file(GLOB_RECURSE CORE_FILES CONFIGURE_DEPENDS
  include/magis_swarm_control/mission/* include/magis_swarm_control/high_level_controller/* ${CORE_SRC})
foreach(f ${CORE_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|std_srvs|nav_msgs|geometry_msgs|magisros_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include outside ros/: ${f}: ${ros_include}")
  endif()
endforeach()

add_library(magis_swarm_core STATIC ${CORE_SRC})
target_include_directories(magis_swarm_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(magis_swarm_core PUBLIC magis_swarm_common::magis_swarm_common magis_low_level::magis_low_level magis_safety::magis_safety Threads::Threads)
set_target_properties(magis_swarm_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------------------------
# magis_swarm_ros + the node
# ---------------------------------------------------------------------------------------------
file(GLOB ROS_SRC CONFIGURE_DEPENDS src/ros/*.cpp)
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

# tests (gtest, no ROS): mission and high level. The low level and the safety rules have their tests in their own packages.
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t fault_hold_test view_fit_test formation_settle_test park_spots_test command_queue_test solo_wave_test recovery_test)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} magis_swarm_core)
  endforeach()
endif()

# the YAML settings are in the package magis_config
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
