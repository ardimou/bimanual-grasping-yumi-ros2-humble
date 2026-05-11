from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_share = get_package_share_directory('pose_estimator')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='pose_estimator',
            executable='my_node',               # from setup.py entry_points
            name='bolt_3d_estimator',
            output='screen',
            parameters=[params_file],
        )
    ])

