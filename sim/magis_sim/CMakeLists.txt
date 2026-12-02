cmake_minimum_required(VERSION 3.8)
project(magis_sim)

find_package(ament_cmake REQUIRED)

# Gazebo simulation launch: ros2 launch magis_sim sim.launch.py part:=world|drones
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
