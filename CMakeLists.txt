cmake_minimum_required(VERSION 3.5)
project(magis_bringup)
# Workspace tooling only (Docker image, Makefile, docs): nothing to build or install.
find_package(ament_cmake REQUIRED)
ament_package()
