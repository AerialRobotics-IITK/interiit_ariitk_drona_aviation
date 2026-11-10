cmake_minimum_required(VERSION 3.10)
project(magis_gazebo)

# Gazebo Classic plugin + models + worlds for MagisV2 SITL (like ardupilot_gazebo).
# Builds standalone (plain CMake) or inside a colcon workspace (ament_cmake,
# which also installs GAZEBO_MODEL_PATH / GAZEBO_PLUGIN_PATH hooks).

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(gazebo REQUIRED)
find_package(ament_cmake QUIET)

add_library(MagisPlugin SHARED src/MagisPlugin.cc)
target_include_directories(MagisPlugin PUBLIC include ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(MagisPlugin ${GAZEBO_LIBRARIES})
target_compile_options(MagisPlugin PRIVATE -Wall -Wextra)
link_directories(${GAZEBO_LIBRARY_DIRS})

# visual only: spins the prop meshes in the Gazebo window (from MagisPlugin's rotor commands)
add_library(MagisPropVisual SHARED src/MagisPropVisual.cc)
target_include_directories(MagisPropVisual PUBLIC ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(MagisPropVisual ${GAZEBO_LIBRARIES})
target_compile_options(MagisPropVisual PRIVATE -Wall -Wextra)

install(TARGETS MagisPlugin MagisPropVisual LIBRARY DESTINATION lib)
install(DIRECTORY models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/preview_model.sh scripts/render_model.py scripts/make_aruco_textures.py
        DESTINATION lib/${PROJECT_NAME})

if(ament_cmake_FOUND)
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
  ament_package()
endif()
