from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'pose_estimator'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/weights', glob('weights/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adimou',
    maintainer_email='ardimou@physics.auth.gr',
    description='Pose estimator with YOLO and depth fusion',
    license='TODO',
    entry_points={
        'console_scripts': [
            'my_node = pose_estimator.lettuce_node_ros2:main',
        ],
    },
)
