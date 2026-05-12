## Bimanual Grasping Lettuce

Ros 2 Humble pipeline of detection, pose estimation and dual motion planning, tested on a ABB Yumi robot. We use a Moveit RRT planner to plan to a pose close to the detected object and then cartesian planners to approach and lift it.

We include modified code from the generic abb driver abb_ros2 (https://github.com/PickNikRobotics)
