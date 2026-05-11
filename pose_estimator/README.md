## Bolt Pose Estimation (ROS2 PKG)
### Overview

Bolt Pose Estimation is a ROS2 Python package that detects a bolt in RGB images and estimates its 3D pose using synchronized RGB, depth, and camera intrinsic data.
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

### Docker Usage

The package includes a ready-to-use Docker development environment.

1. Build the Docker image

```
docker compose build
```

2. Start the container (detached mode)
```
docker compose up -d
```

This automatically:
- Launches ROS2
- Builds the workspace (colcon build)
- Runs the pose_estimator node
- Logs will appear in your terminal.

3. Attach to the running container (optional)

If you want an interactive shell:

```
docker exec -it bpe_dev bash
```

3. Trigger bolt detection from host
```
ros2 service call /bolt_task_planner/trigger_execution/enable "{}"
```


