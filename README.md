# 4reel stereo camera for ROS 2

The RKOS camera computes stereo depth and runs YOLO. This package runs on
the ROS 2 computer. Both nodes contact the camera directly over HTTP.

```text
RKOS camera
  ├── images and status ──► fourreel_cam ──► metric depth and color preview
  │                               │
  │                         left and right images
  │                               ▼
  └── detection results ──► fourreel_yolo ──► detections and annotated images
```

## Build and run

These commands assume ROS 2 Jazzy, Bash and a workspace with this repository
under `src/4reel_ros2`. Run them from the workspace root. For Zsh, use the
corresponding `setup.zsh` files.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/4reel_ros2 --ignore-src -y
colcon build --packages-select fourreel_camera
source install/setup.bash
ros2 launch fourreel_camera fourreel.launch.py
```

Launch leaves the camera's capture state unchanged. In another terminal,
source the workspace and check the camera. Start stereo capture if needed.

```bash
source install/setup.bash
ros2 service call /fourreel_cam/status fourreel_camera/srv/GetCameraStatus "{}"
ros2 service call /fourreel_cam/start std_srvs/srv/Trigger "{}"
ros2 topic hz /left/image_raw
```

Press Ctrl+C to stop measuring the rate. To stop capture, run

```bash
ros2 service call /fourreel_cam/stop std_srvs/srv/Trigger "{}"
```

Status returns `success`, the camera JSON in `message`, and three flags
(`capturing`, `detection_enabled`, `detection_failed`). Enable detection in
the camera dashboard if needed. Starting capture leaves that setting unchanged.

## Launch arguments and node parameters

```bash
ros2 launch fourreel_camera fourreel.launch.py \
  camera_url:=http://192.168.77.1 publish_rate:=5.0 poll_rate:=5.0
```

The example shows the defaults. Both nodes use `camera_url`.
`publish_rate` controls camera polling and `poll_rate` controls detection
polling, in Hz. Use positive decimal values. Timers are created at startup,
so restart with the new rates. HTTP latency can limit the actual rate.

To run nodes individually, use `ros2 run fourreel_camera fourreel_cam` or
`ros2 run fourreel_camera fourreel_yolo`. Detection messages work independently.
The overlays require the corresponding monochrome image topics.

## Follow a frame from HTTP to ROS

All images use `sensor_msgs/msg/Image`. Dimensions below describe the
current RKOS configuration. BMP and PGM dimensions come from their headers.

| HTTP GET or input | ROS topic | Data |
|---|---|---|
| `/api/left.bmp` | `/left/image_raw` | 224 × 140 mono8 |
| `/api/right.bmp` | `/right/image_raw` | 224 × 140 mono8 |
| Left BMP palette | `/left/image_corrected` | 224 × 140 mono8, display corrected |
| Right BMP palette | `/right/image_corrected` | 224 × 140 mono8, display corrected |
| OpenCV BMP decode | `/left/image_opencv` | 224 × 140 mono8 |
| OpenCV BMP decode | `/right/image_opencv` | 224 × 140 mono8 |
| `/api/depth.pgm` | `/depth/image_raw` | 224 × 140 16UC1, millimetres, zero invalid |
| `/api/depth.bmp` | `/depth/image_color` | 224 × 140 bgr8 preview |
| `/api/detections` | `/yolo/detections` | vision_msgs/msg/Detection2DArray |
| Left image and boxes | `/yolo/left/image_annotated` | bgr8 |
| Right image and boxes | `/yolo/right/image_annotated` | bgr8 |

The detection response starts with 320 × 200 grayscale pixels (64,000 bytes).
The remaining JSON contains COCO IDs, confidence and box edges scaled by
1,000. The node publishes scores from 0 to 1 and boxes in 320 × 200 pixel
coordinates. For example, a left edge of 500 maps to x = 160 in the detection
frame and x = 112 in a 224-pixel-wide preview.

RKOS detects on the left camera. Both overlays scale those boxes onto the
latest images. The right overlay lacks stereo disparity correction and can
be offset. Separate HTTP requests can return different frames, even when
the node assigns the same polling timestamp. Check alignment and timing
before using boxes to measure object depth.

The raw image topics contain the BMP pixel indices. The corrected topics use
the grayscale palette embedded in those same BMP responses. RKOS uses this
palette to remove the sensor black level and brighten midtones. Both image
variants are `mono8`. The corrected images are generated only while a
subscriber is connected, and require no extra HTTP requests. The YOLO
The OpenCV topics decode the same BMP response with `cv::imdecode()`, allowing
students to compare the library result with the manual palette conversion.
The YOLO overlays continue to use the raw image topics.

Status uses `GET /api/status`. Start and stop use form-encoded
`POST /api/capture` with `X-4reel-control: 1` and either
`enabled=1&mode=depth` or `enabled=0`.

## Reading the code

1. Start in [camera_main.cpp](src/camera_main.cpp). Find where ROS creates
   the node and starts processing callbacks.
2. Open [camera_node.hpp](include/fourreel_camera/camera_node.hpp) to see
   the services and publishers. Follow the timer to `publish_images()` in
   [camera_node.cpp](src/camera_node.cpp). These form `fourreel_camera_node`.
3. Explore `fourreel_common`. [http_client.cpp](src/http_client.cpp) collects
   response bytes and [image_codec.cpp](src/image_codec.cpp) converts them
   into ROS images. Look for the depth byte-order conversion.
4. Follow [yolo_main.cpp](src/yolo_main.cpp) into the
   [YoloNode declaration](include/fourreel_camera/yolo_node.hpp) and
   [implementation](src/yolo_node.cpp). Trace polling, parsing and drawing
   in the `fourreel_yolo_node` library.
5. [CMakeLists.txt](CMakeLists.txt) links these three internal libraries
   into two executables. [The launch file](launch/fourreel.launch.py)
   starts both with a shared camera address.

## Troubleshooting

- **Package missing** — Source the workspace in each terminal and check
  `ros2 pkg executables fourreel_camera`.
- **No images** — Check `curl http://192.168.77.1/api/status` and confirm
  capture is active in depth mode. Metric depth also requires calibration.
- **Gray depth in rqt** — Select `/depth/image_color` for the color preview.
- **No detections** — Check the status flags and `ros2 topic echo /yolo/detections`.
  HTTP 204 means no analyzed frame is available. An empty array means the
  analyzed frame had no detections.

## License

This project is licensed under the [MIT License](LICENSE).
