cmake_minimum_required(VERSION 3.8)
project(magis_fusion)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)
find_package(yaml_cpp_vendor REQUIRED)

include_directories(include)

# ---------------------------------------------------------------------------------------------
# magis_fusion_core: the filter, PnP, fault injector, parameters, recordings, replay.
# Plain C++17 + Eigen (+ OpenCV for the PnP, yaml-cpp for the replay); it must NOT touch ROS.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE CORE_SRC CONFIGURE_DEPENDS
  src/utils/*.cpp src/estimator/*.cpp src/camera/*.cpp src/faults/*.cpp src/io/*.cpp src/replay/*.cpp)
file(GLOB_RECURSE CORE_FILES CONFIGURE_DEPENDS
  include/magis_fusion/utils/* include/magis_fusion/estimator/* include/magis_fusion/camera/*
  include/magis_fusion/faults/* include/magis_fusion/io/* include/magis_fusion/replay/* ${CORE_SRC})
foreach(f ${CORE_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|nav_msgs|geometry_msgs|sensor_msgs|magisros_msgs|magis_aruco_msgs|diagnostic_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include outside ros/: ${f}: ${ros_include}")
  endif()
endforeach()

add_library(magis_fusion_core STATIC ${CORE_SRC})
target_include_directories(magis_fusion_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(magis_fusion_core PUBLIC ${OpenCV_LIBS})
ament_target_dependencies(magis_fusion_core PUBLIC yaml_cpp_vendor)
target_link_libraries(magis_fusion_core PUBLIC yaml-cpp)
set_target_properties(magis_fusion_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# offline replay (no ROS at run time)
add_executable(ekf2_replay src/replay_main.cpp)
target_link_libraries(ekf2_replay magis_fusion_core)

# ---------------------------------------------------------------------------------------------
# magis_fusion_ros + the three nodes (one main.cpp, the program chosen by MAGIS_PROGRAM)
# ---------------------------------------------------------------------------------------------
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(magisros_msgs REQUIRED)
find_package(magis_aruco_msgs REQUIRED)

file(GLOB ROS_SRC CONFIGURE_DEPENDS src/ros/*.cpp)
add_library(magis_fusion_ros STATIC ${ROS_SRC})
target_link_libraries(magis_fusion_ros PUBLIC magis_fusion_core)
ament_target_dependencies(magis_fusion_ros PUBLIC rclcpp nav_msgs geometry_msgs sensor_msgs std_msgs diagnostic_msgs
  magisros_msgs magis_aruco_msgs)

foreach(prog ekf2_node:Ekf2Node tof_sim_node:ToFSimNode ekf2_recorder:RecorderNode)
  string(REPLACE ":" ";" pair ${prog})
  list(GET pair 0 exe)
  list(GET pair 1 cls)
  add_executable(${exe} src/main.cpp)
  target_compile_definitions(${exe} PRIVATE MAGIS_PROGRAM=${cls})
  target_link_libraries(${exe} magis_fusion_ros)
  install(TARGETS ${exe} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(TARGETS ekf2_replay DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/ekf2_analyse.py scripts/ekf2_tune.py scripts/ekf2_fault_campaign.py
  scripts/ekf2_sim_experiment.sh DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------------------------------------
# tests (gtest, no ROS): synthetic flights through the core
# ---------------------------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(magis_fusion_tests
    test/synthetic_flight.cpp test/test_rotation.cpp test/test_params.cpp test/test_ekf2.cpp
    test/test_faults.cpp test/test_pnp.cpp
    TIMEOUT 600)
  target_include_directories(magis_fusion_tests PRIVATE test)
  target_link_libraries(magis_fusion_tests magis_fusion_core)
  target_compile_definitions(magis_fusion_tests PRIVATE MAGIS_FUSION_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
endif()

ament_package()
