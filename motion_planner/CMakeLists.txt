cmake_minimum_required(VERSION 3.8)
project(motion_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(grasp_planner_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV 4 REQUIRED core imgproc)
find_package(cv_bridge REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(image_transport REQUIRED)
find_package(image_geometry REQUIRED)
find_package(OpenMP REQUIRED)
find_package(cvx REQUIRED)


################################## motion_planning_service ###########################################

add_executable(planning_service 
src/masked_point_cloud.cpp
src/masked_point_cloud.hpp
src/motion_planning_service.cpp
src/motion_planning_node.cpp
src/motion_planning_node.hpp
src/moveit_ik.cpp
src/moveit_ik.hpp 
src/viz.cpp 
)

target_include_directories(planning_service PUBLIC
$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>
${OpenCV_INCLUDE_DIRS})

target_compile_features(planning_service PUBLIC cxx_std_17)  # Require C++17

ament_target_dependencies(planning_service
  rclcpp  std_msgs sensor_msgs geometry_msgs 
  cv_bridge Eigen3 cvx
  visualization_msgs
  image_transport
  image_geometry
  tf2
  tf2_ros tf2_eigen
  moveit_ros_planning_interface
  grasp_planner_msgs
)
target_link_libraries(planning_service Eigen3::Eigen cvx OpenMP::OpenMP_CXX)


install(TARGETS planning_service DESTINATION lib/${PROJECT_NAME})


install(
  DIRECTORY launch data config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/task_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
