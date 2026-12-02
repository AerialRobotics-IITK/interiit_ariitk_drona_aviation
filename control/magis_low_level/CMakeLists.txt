cmake_minimum_required(VERSION 3.8)
project(magis_low_level)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(magis_swarm_common REQUIRED)

# ---------------------------------------------------------------------------------------------
# magis_low_level: velocity loop, attitude, thrust, the per-drone cascade. Plain C++17 + Eigen, it must NOT touch ROS.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE LOW_SRC CONFIGURE_DEPENDS src/low_level_controller/*.cpp)
file(GLOB_RECURSE LOW_FILES CONFIGURE_DEPENDS include/magis_swarm_control/low_level_controller/* ${LOW_SRC})
foreach(f ${LOW_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|std_srvs|nav_msgs|geometry_msgs|magisros_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include in a package that must stay ROS-free: ${f}: ${ros_include}")
  endif()
endforeach()

add_library(magis_low_level STATIC ${LOW_SRC})
target_include_directories(magis_low_level PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(magis_low_level PUBLIC magis_swarm_common::magis_swarm_common)
set_target_properties(magis_low_level PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS magis_low_level EXPORT export_magis_low_level
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(yaw_lock_test test/yaw_lock_test.cpp)
  target_link_libraries(yaw_lock_test magis_low_level)
endif()

ament_export_include_directories(include)
ament_export_targets(export_magis_low_level HAS_LIBRARY_TARGET)
ament_export_dependencies(magis_swarm_common Eigen3)
ament_package()
