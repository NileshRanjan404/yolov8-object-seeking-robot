# The Great Object Hunt

A ROS 2 node that finds an object you name, drives a simulated robot to it and stops in front of it. It uses YOLOv8 to recognise the object and a depth camera to measure how far away it is.

I built it for Assignment 4 (Sensors & Perception) of Summer of Robotics, June 2026.

[![The robot turning until it sees the fire hydrant, then driving to it and stopping, in Gazebo](docs/media/object_hunt.gif)](docs/media/object_hunt.mp4)

*Sped up 4 times. Click for the full recording, or [download it](docs/media/object_hunt.mp4?raw=true) (3 min 42 s, 5 MB).*

In the recorded Gazebo run, the target was `fire hydrant`. The robot turned until it saw the hydrant, drove towards it and reported "Mission Completed" at 0.72 m. The run was recorded in June 2026, before the depth handling below was improved.

## How it works

1. **Choose a target.** You type an object name in the terminal. All other detections are ignored.
2. **Search.** While the target is not visible, the robot turns on the spot at 0.3 rad/s.
3. **Measure distance.** The node takes the median of a 5 x 5 pixel patch of the depth image at the centre of the detected box, and skips invalid readings.
4. **Approach.** The robot drives at 0.3 m/s and steers to keep the target in the middle of the image. If several objects match, it goes to the nearest one.
5. **Stop.** At 0.8 m or closer, it publishes zero velocity and ends the mission.

If the target is visible but there is no valid depth reading, the robot stops and waits.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `camera/image` | `sensor_msgs/Image` | subscribed |
| `camera/depth_image` | `sensor_msgs/Image` (metres) | subscribed |
| `cmd_vel` | `geometry_msgs/Twist` | published |

## What is given and what I wrote

The course starter code provided the YOLOv8 detection, the bounding boxes, the object centres and the dashboard window. I added the target input, depth distance, search, approach and stopping.

## Running it

This repo has only the modified node. The robot, the Gazebo world and the two packages used below come from the course and are not included here.

You need ROS 2 Jazzy, Gazebo, `cv_bridge`, OpenCV and `ultralytics`. Put `yolo_detection_node.py` in the `erc_gazebo_sensors_py` package in place of the starter node, then run:

```bash
colcon build --packages-select erc_gazebo_sensors_py
source install/setup.bash
ros2 launch erc_gazebo_sensors spawn_robot.launch.py

# in a second terminal, after sourcing the workspace
ros2 run erc_gazebo_sensors_py yolo_detection
```

Type an object that YOLOv8 knows, such as `fire hydrant`, `chair` or `bottle`. Press `q` in the detection window to quit.

## Limitations

- Detection ran at about 0.5 frames per second in the recorded run, so the robot reacts late and can stop closer than 0.8 m.
- The camera and depth images are not synchronised, so distances can be wrong while the robot is turning.
- It steers straight at the target and does not avoid obstacles.
- It handles one target per run.

## Files

- [`Source code_modified/yolo_detection_node.py`](Source%20code_modified/yolo_detection_node.py): the node
- [`Short_Report.pdf`](%20Short_Report.pdf): the assignment report
