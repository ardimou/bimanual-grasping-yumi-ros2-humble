cmake_minimum_required(VERSION 3.10)
project(yumi_description)

#find_package(urdf REQUIRED)
find_package(ament_cmake REQUIRED)

# Declare the package
ament_package()

install(DIRECTORY launch meshes urdf rviz DESTINATION share/${PROJECT_NAME})

