cmake_minimum_required(VERSION 3.14)
project(abe_description)

find_package(ament_cmake REQUIRED)

# Put this package's share dir on GZ_SIM_RESOURCE_PATH so package:// URIs into it resolve in Gazebo. RViz resolves package:// on its own through the ament index.
ament_environment_hooks("hooks/resource_paths.dsv.in")
ament_environment_hooks("hooks/resource_paths.sh.in")

install(DIRECTORY
  meshes
  config
  urdf
  rviz
  launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
