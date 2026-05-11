
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_param_builder import ParameterBuilder
import os 
from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction
from launch_ros.actions import PushRosNamespace

# may raise PackageNotFoundError

import yaml

def load_yaml(package_name, file_path):
    pkg_path = get_package_share_directory(package_name)
    full_path = os.path.join(pkg_path, file_path)
    with open(full_path, 'r') as f:
        return yaml.safe_load(f)

def generate_launch_description():
    # Declare arguments
    declared_arguments = []
   
    declared_arguments.append(
        DeclareLaunchArgument(
            'description_package',
            default_value='yumi_description',
            description='Description package with robot URDF/xacro files. Usually the argument \
                         is not set, it enables use of a custom description.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'description_file',
            default_value='yumi.xacro',
            description='URDF/XACRO description file with the robot.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'moveit_config_package',
            default_value='yumi_moveit',
            description='moveit package',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'start_rviz',
            default_value='true',
            description='Start RViz.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'start_virtual_camera',
            default_value='false',
            description='Start virtual camera',
        )
    )
  
    declared_arguments.append(
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace of launched nodes, useful for multi-robot setup. \
                         If changed than also the namespace in the controllers \
                         configuration needs to be updated. Expected format "<ns>/".',
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'camera_namespace',
            default_value='/camera',
            description='Namespace of camera where I should find image_raw and camerainfo topics',
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'camera_frame',
            default_value='rs_color_optical_frame',
            description='The topic where camera static tf transform is published',
        )
    )
   
    # Initialize Arguments
  
    description_package = LaunchConfiguration('description_package')
    description_file = LaunchConfiguration('description_file')
    start_rviz = LaunchConfiguration('start_rviz')
    namespace = LaunchConfiguration('namespace')
    camera_frame = LaunchConfiguration('camera_frame')
    moveit_config_package = LaunchConfiguration("moveit_config_package")
    

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare(description_package), 'urdf', description_file]
            ), ' ',
            'description_package:=', description_package,
            ' ',
        ]
    )

    robot_description = {'robot_description': robot_description_content}
    
    robot_description_kinematics = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), "config", "kinematics-planning.yaml"]
    )

    package_path = get_package_share_directory('yumi_moveit')
    robot_description_kinematics_path = os.path.join(package_path, 'config', 'kinematics-planning.yaml')
    with open(robot_description_kinematics_path, 'r') as f:
        kinematics_params = yaml.safe_load(f)
   
    # robot_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         FindPackageShare('iiwa_bringup'),
    #         '/launch',
    #         '/iiwa_dual.launch.py'
    #     ]),
    #     launch_arguments={
    #         'description_package': description_package,
    #         'description_file': description_file,
    #         'start_rviz': start_rviz,
    #         'namespace': namespace
    #     }.items()
    # )
    
    robot_mask_node = Node(
        package="ros2_virtual_camera",
        executable="robot_mask",
        #namespace=namespace,
        output="screen",
        parameters=[
            robot_description,
            { "camera_frame": camera_frame, 'use_sim_time': True}
        ]
    )

    graspnet_service_node = Node(
        package="graspnet_service",
        executable="service",
        namespace=namespace,
        output="screen"
    )
  
    package_share_directory = get_package_share_directory('motion_planner')
    
    motion_planning_config = os.path.join(
            package_share_directory,
            'config',
            'params-rs.yaml'
    )        
    
    # grasp_candidates_node = Node(
    #     package="grasp_planner",
    #     executable="grasp_candidates_service",
    #     namespace=namespace,
    #     output="screen",
    #     parameters=[
    #         grasp_candidates_config
    #     ],
    # )

    # grasp_candidates_filter_node = Node(
    #     package="grasp_planner",
    #     executable="grasp_candidates_filter_service",
    #     namespace=namespace,
    #     output="screen",
    #     parameters=[
    #          robot_description_kinematics
    #     ],
    # )

    motion_planning_node = Node(
        package="motion_planner",
        executable="planning_service",
        namespace=namespace,
        output="screen",
        parameters=[robot_description_kinematics, motion_planning_config, {'use_sim_time': False}],
    )
    
    nodes = [
 ##       camera_tf_node,
        robot_mask_node,
        motion_planning_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
