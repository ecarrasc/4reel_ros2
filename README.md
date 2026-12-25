# 4reel ROS 2

ROS 2 integration for the 4reel stereo camera running RKOS. The camera runs
its own capture and YOLO services; this repository provides ROS 2 nodes on a
separate computer.

## `fourreel_cam`

`fourreel_cam` communicates with the camera over HTTP. It provides the
`/control` service and publishes monochrome stereo images and depth images.

Parameters:

```text
camera_url:   http://192.168.77.1
publish_rate: 5.0
```

Topics:

```text
/left/image_raw   sensor_msgs/msg/Image, mono8
/right/image_raw  sensor_msgs/msg/Image, mono8
/depth/image_raw  sensor_msgs/msg/Image, 16UC1 (millimetres)
/depth/image_color sensor_msgs/msg/Image, bgr8 (visualization)
```

Services:

```bash
ros2 service call /fourreel_cam/start std_srvs/srv/Trigger "{}"
ros2 service call /fourreel_cam/stop std_srvs/srv/Trigger "{}"
ros2 service call /fourreel_cam/status fourreel_camera/srv/GetCameraStatus "{}"
```

POST requests include the required `X-4reel-control: 1` header.

## `fourreel_yolo`

The YOLO node independently polls the camera's detection endpoint and
publishes:

```text
/yolo/detections  vision_msgs/msg/Detection2DArray
/yolo/left/image_annotated   sensor_msgs/msg/Image, bgr8
/yolo/right/image_annotated  sensor_msgs/msg/Image, bgr8
```

Run it with:

```bash
ros2 run fourreel_camera fourreel_yolo --ros-args \
  -p camera_url:=http://192.168.77.1
```

The camera must be capturing before detections become available. A `204`
response means that no analyzed frame is ready yet.

## Launch both nodes

```bash
ros2 launch fourreel_camera fourreel.launch.py
```

The launch arguments can override the camera address and rates:

```bash
ros2 launch fourreel_camera fourreel.launch.py \
  camera_url:=http://192.168.77.1 \
  publish_rate:=5.0 \
  poll_rate:=5.0
```

Launching does not start camera capture automatically. Start it explicitly:

```bash
ros2 service call /fourreel_cam/start std_srvs/srv/Trigger "{}"
```

## Build

From a sourced ROS 2 workspace:

```bash
colcon build --packages-select fourreel_camera
source install/setup.bash
ros2 run fourreel_camera fourreel_cam --ros-args \
  -p camera_url:=http://192.168.77.1
```
