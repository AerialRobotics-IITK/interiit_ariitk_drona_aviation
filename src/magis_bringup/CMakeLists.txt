cmake_minimum_required(VERSION 3.5)
project(magis_bringup)
# make sim (launch/sim.launch.py) plus workspace tooling (Docker image, Makefile, docs).
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
