## Bolt Pose Estimation (ROS2 PKG)
### Overview

Pose Estimation is a ROS2 Python package that detects an object that our detector is trained to recognize (tested with lettuces) in RGB images and estimates its 3D pose using synchronized RGB, depth, and camera intrinsic data.
The detection is powered by YOLOv8, and depth fusion is used to compute a precise 3D position and orientation.

The node publishes the final estimated pose as a standard ROS2 geometry_msgs/Pose message.


### ROS Topics/Service
Subscribed Topics
Topic	Type	Description
- /image	sensor_msgs/Image	
- /depth/image_raw	sensor_msgs/Image	
- /camera_info	sensor_msgs/CameraInfo	

Published Topics
Topic	Type	Description
- /bolt/pose_predicted	geometry_msgs/Pose	Final estimated bolt pose
- /bolt/annotated sensor_msgs/Image BBox of bolt detection

Service
Service	Type	Description
- /enable_bolt_detection	std_srvs/Empty	Triggers one detection and pose estimation cycle

### Built & Run
Build the package
```
colcon build --packages-select pose_estimator
source install/setup.bash
```
Launch the node
```
ros2 launch pose_estimator avanti.launch.py
```
Trigger bolt detection
```
ros2 service call /bolt_task_planner/trigger_execution/enable "{}"
```



