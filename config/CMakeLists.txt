cmake_minimum_required(VERSION 3.8)
project(magis_config)

find_package(ament_cmake REQUIRED)

# the folder layout is the layout of share/magis_config: share/magis_config/<group>/<file>.yaml
install(DIRECTORY swarm control safety localization sim monitoring profiles
  DESTINATION share/${PROJECT_NAME})
install(FILES drones.yaml markers.yaml real.yaml
  DESTINATION share/${PROJECT_NAME})

ament_package()
