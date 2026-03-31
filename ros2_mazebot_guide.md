# ROS2 MazeBot Command Guide

## 0. Navigate to Workspace

``` bash
cd path/to/ROBOCON26/ros2_ws
```

## 1. Build Docker Image (only when needed)

``` bash
docker build -t ros2_robot .
```

## 2. Start Container

``` bash
sudo docker run -it \
  --network=host \
  --privileged \
  -v $(pwd):/ros2_ws \
  ros2_robot
```

## 3. Build ROS Workspace

``` bash
cd /ros2_ws
colcon build
```

## 4. Source ROS (every time)

``` bash
source install/setup.bash
```

## 5. Run Node

``` bash
ros2 run mazebot_bridge bridge_node
```

## 6. Run with Launch File

``` bash
ros2 launch mazebot_bridge bringup.launch.py
```

## 7. Run Tests

``` bash
pip install pytest
pytest src/mazebot_bridge/test/test_bridge_node.py
```

## 8. Debug Commands

### List topics

``` bash
ros2 topic list
```

### Echo ultrasonic data

``` bash
ros2 topic echo /ultrasonic_cm
```

### Send movement command

``` bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

### Stop robot

``` bash
ros2 service call /stop_robot std_srvs/srv/Trigger
```

## 9. Typical Dev Loop

``` bash
docker run -it --network=host --privileged -v $(pwd):/ros2_ws ros2_robot

cd /ros2_ws
colcon build
source install/setup.bash

ros2 run mazebot_bridge bridge_node
```

## 10. Useful Alias

``` bash
alias ros2bot='docker run -it --network=host --privileged -v $(pwd):/ros2_ws ros2_robot'
```

## 11. Common Errors

### ROS not found

``` bash
source install/setup.bash
```

### Package not found

``` bash
colcon build
```

### Code changes not applied

``` bash
colcon build
```

### Testing
Inside docker:
```
python3 -m pytest src/mazebot_bridge/test/test_bridge_node.py
```