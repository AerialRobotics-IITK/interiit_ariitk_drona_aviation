cmake_minimum_required(VERSION 3.5)
project(magis_formation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -O2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The planner (copied from formation_making/, which stays the place it is developed and tested)
add_library(formation_planner STATIC src/formation_planner.cpp)
target_include_directories(formation_planner PUBLIC include)

add_executable(plan_cli src/plan_cli.cpp)
target_link_libraries(plan_cli formation_planner)

install(TARGETS plan_cli DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/formation_node scripts/trajectory_recorder scripts/swarm_plot DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_formation test)
endif()

ament_package()
