cmake_minimum_required(VERSION 3.14)
project(abe_gazebo)

find_package(ament_cmake REQUIRED)

# Put the models and worlds on GZ_SIM_RESOURCE_PATH so model://abe and the world file name resolve.
ament_environment_hooks("hooks/resource_paths.dsv.in")
ament_environment_hooks("hooks/resource_paths.sh.in")

install(DIRECTORY
  models
  worlds
  DESTINATION share/${PROJECT_NAME})

ament_package()
