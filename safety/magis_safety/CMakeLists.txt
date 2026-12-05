cmake_minimum_required(VERSION 3.8)
project(magis_safety)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(magis_swarm_common REQUIRED)

# ---------------------------------------------------------------------------------------------
# magis_safety: every safety rule, each in its own file. Plain C++17 + Eigen, it must NOT touch ROS.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE SAFETY_SRC CONFIGURE_DEPENDS src/safety/*.cpp)
file(GLOB_RECURSE SAFETY_FILES CONFIGURE_DEPENDS include/magis_swarm_control/safety/* ${SAFETY_SRC})
foreach(f ${SAFETY_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|std_srvs|nav_msgs|geometry_msgs|magisros_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include in a package that must stay ROS-free: ${f}: ${ros_include}")
  endif()
endforeach()

add_library(magis_safety STATIC ${SAFETY_SRC})
target_include_directories(magis_safety PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(magis_safety PUBLIC magis_swarm_common::magis_swarm_common)
set_target_properties(magis_safety PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS magis_safety EXPORT export_magis_safety
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t camera_view_test start_spread_test retreat_test takeoff_stagger_test out_of_view_test collision_push_test)
    ament_add_gtest(${t} test/${t}.cpp)
    target_link_libraries(${t} magis_safety)
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_targets(export_magis_safety HAS_LIBRARY_TARGET)
ament_export_dependencies(magis_swarm_common Eigen3)
ament_package()
