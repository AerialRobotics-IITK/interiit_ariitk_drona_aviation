cmake_minimum_required(VERSION 3.8)
project(magis_swarm_common)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------------------------
# magis_swarm_common: structs, types and math helpers. Plain C++17 + Eigen, it must NOT touch ROS.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE COMMON_SRC CONFIGURE_DEPENDS src/utils/*.cpp)
file(GLOB_RECURSE COMMON_FILES CONFIGURE_DEPENDS include/magis_swarm_control/utils/* ${COMMON_SRC})
foreach(f ${COMMON_FILES})
  file(STRINGS ${f} ros_include REGEX "^[ \t]*#[ \t]*include[ \t]*[<\"](rclcpp|rcl/|rmw/|ament_index_cpp|std_msgs|std_srvs|nav_msgs|geometry_msgs|magisros_msgs)")
  if(ros_include)
    message(FATAL_ERROR "ROS include in a package that must stay ROS-free: ${f}: ${ros_include}")
  endif()
endforeach()

add_library(magis_swarm_common STATIC ${COMMON_SRC})
target_include_directories(magis_swarm_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(magis_swarm_common PUBLIC Eigen3::Eigen Threads::Threads)
set_target_properties(magis_swarm_common PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS magis_swarm_common EXPORT export_magis_swarm_common
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_export_include_directories(include)
ament_export_targets(export_magis_swarm_common HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads)
ament_package()
