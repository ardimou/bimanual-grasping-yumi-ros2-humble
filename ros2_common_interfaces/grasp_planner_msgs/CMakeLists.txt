cmake_minimum_required(VERSION 3.8...3.11)
project(grasp_planner_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
	"srv/GraspPlanner.srv"
	"srv/GraspCandidates.srv"
	"srv/GraspCandidatesFilter.srv"
	"srv/MotionPlanning.srv"
	"srv/Push.srv"
	"srv/PushPlanner.srv"
	"srv/Reachability.srv"
	"srv/GraspNet.srv"
	"srv/GraspBox.srv"
	"srv/Segmentation.srv"
	"msg/Grasp.msg"
	"msg/Box3D.msg"
	"msg/FilteredGrasp.msg"
	"msg/Push.msg"
	DEPENDENCIES std_msgs sensor_msgs geometry_msgs trajectory_msgs 
 )
ament_export_dependencies(rosidl_default_runtime)

ament_package()
