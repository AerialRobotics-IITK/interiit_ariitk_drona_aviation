cmake_minimum_required(VERSION 3.5)
project(magis_bringup)
# real.launch.py (make drones on the real profiles); the Gazebo launch is magis_sim, the YAML settings are magis_config.
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
