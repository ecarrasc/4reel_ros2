^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package fourreel_camera
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-25)
------------------
* Initial ROS 2 release for the 4reel stereo camera running RKOS.
* Added ``fourreel_cam`` services to start and stop stereo capture and query
  camera status over HTTP.
* Published left and right monochrome images, a 16-bit depth map in
  millimetres and a colorized depth preview.
* Added ``fourreel_yolo`` to publish camera detections as
  ``vision_msgs/msg/Detection2DArray`` and draw COCO labels, confidence
  scores and bounding boxes on both previews. Both overlays use detections
  from the left camera.
* Added ``fourreel.launch.py`` to launch both nodes with a shared camera URL
  and separate polling rates. Launching leaves the capture state unchanged.
* Organized the C++ code into reusable camera, YOLO and common libraries.
* Documented setup, the ROS interfaces and the RKOS HTTP API.
* Released under the MIT license.
* Contributors: Edgar Carrasco
