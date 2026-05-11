from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="abb_bringup",
            description='Package with the controller\'s configuration in "config" folder. \
        Usually the argument is not set, it enables use of a custom setup.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="dual_controllers.yaml",
            description="YAML file with the controllers configuration.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_package",
            default_value="",
            description="Description package with robot URDF/XACRO files. Usually the argument \
        is not set, it enables use of a custom description.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_config_package",
            default_value="",
            description="MoveIt configuration package for the robot, e.g. abb_irb1200_5_90_moveit_config",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value="",
            description="URDF/XACRO description file with the robot, e.g. irb1200_5_90.xacro",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix",
            default_value='""',
            description="Prefix of the joint names, useful for \
        multi-robot setup. If changed then also joint names in the controllers' configuration \
        have to be updated.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Start robot with fake hardware mirroring command to its states.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "rws_ip",
            default_value="None",
            description="IP of RWS computer. \
            Used only if 'use_fake_hardware' parameter is false.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "rws_port",
            default_value="80",
            description="Port at which RWS can be found. \
            Used only if 'use_fake_hardware' parameter is false.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "fake_sensor_commands",
            default_value="false",
            description="Enable fake command interfaces for sensors used for simple simulations. \
            Used only if 'use_fake_hardware' parameter is true.",
        )
    ),
    declared_arguments.append(
       DeclareLaunchArgument(
           "forward_left_controller",
           default_value="left_forward_controller",
           description="Robot controller to start.",
       )
       ),
    declared_arguments.append(
       DeclareLaunchArgument(
           "forward_right_controller",
           default_value="right_forward_controller",
           description="Robot controller to start.",
       )
       ),
    declared_arguments.append(
        DeclareLaunchArgument(
            "left_arm_controller",
            default_value="left_arm_controller",
            description="Robot controller to start.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "right_arm_controller",
            default_value="right_arm_controller",
            description="Robot controller to start.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "full_arm_controller",
            default_value="full_arm_controller",
            description="Robot controller to start.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz", default_value="true", description="Launch RViz?"
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            "configure_via_rws",
            default_value="true",
            description="If false, the robot description will be generate from joint information \
            in the ros2_control xacro. Used only if 'use_fake_hardware' parameter is false.",
        )
    )

    # Initialize Arguments
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    description_package = LaunchConfiguration("description_package")
    moveit_config_package = LaunchConfiguration("moveit_config_package")
    description_file = LaunchConfiguration("description_file")
    prefix = LaunchConfiguration("prefix")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands")
    rws_ip = LaunchConfiguration("rws_ip")
    rws_port = LaunchConfiguration("rws_port")
    left_arm_controller = LaunchConfiguration("left_arm_controller")
    right_arm_controller = LaunchConfiguration("right_arm_controller")
    full_arm_controller = LaunchConfiguration("full_arm_controller")
    forward_left_controller = LaunchConfiguration("forward_left_controller")
    forward_right_controller = LaunchConfiguration("forward_right_controller")
    launch_rviz = LaunchConfiguration("launch_rviz")
    configure_via_rws = LaunchConfiguration("configure_via_rws")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(description_package), "urdf", description_file]
            ),
            " ",
            "prefix:=",
            prefix,
            " ",
            "use_fake_hardware:=",
            use_fake_hardware,
            " ",
            "fake_sensor_commands:=",
            fake_sensor_commands,
            " ",
            "rws_ip:=",
            rws_ip,
            " ",
            
            "rws_port:=",
            rws_port,
            " ",
            
            "configure_via_rws:=",
            configure_via_rws,
            " ",
        ]
    )
    #robot_description = {"robot_description": robot_description_content}
    robot_description = {
    "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    robot_controllers = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", controllers_file]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), "rviz", "moveit.rviz"]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
       #remappings=[
       #("/joint_states", "/rws_client/joint_states")]
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
        #remappings=[
        #("/rws_client/joint_states", "/joint_states")]
    )

    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ]
    )
    
    forward_left_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["forward_left_controller", "-c", "/controller_manager"],
    )
    
    forward_right_spawner = Node(
      package="controller_manager",
       executable="spawner",
       arguments=["forward_right_controller", "-c", "/controller_manager"],
    )

    joint_left_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_arm_controller", "-c", "/controller_manager"]
    )
    
    joint_right_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_arm_controller", "-c", "/controller_manager"],
    )
    
    joint_controller_full_arm = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["full_arm_controller", "-c", "/controller_manager"]
    )
    
    controller_ready_event = RegisterEventHandler(
        OnProcessStart(
            target_action=control_node,
            on_start=[
                TimerAction(
                    period=100.0,  # Wait a bit to ensure control_node initializes
                    actions=[
                        joint_state_broadcaster_spawner,
                        joint_left_arm_controller,
                        joint_right_arm_controller,
                    ],
                )
            ],
        )
    )
    

    nodes_to_start = [
        control_node,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        joint_left_arm_controller,
        joint_right_arm_controller,
        rviz_node 
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)
