cmake_minimum_required(VERSION 3.8)
project(garuda_description)

find_package(ament_cmake REQUIRED)

# Gazebo models (garuda, garuda_base, later: rover, tether, victims) and PX4 airframes
install(DIRECTORY models px4
  DESTINATION share/${PROJECT_NAME})

# Let Gazebo find the models when this workspace is sourced
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
