# SPDX-FileCopyrightText: 2026 Edgar Carrasco
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.8)
project(fourreel_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(CURL REQUIRED)

# Generate the status service before compiling CameraNode.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetCameraStatus.srv"
)

ament_export_dependencies(rosidl_default_runtime)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Both nodes use the HTTP client. The camera also uses the image decoders.
add_library(fourreel_common STATIC
  src/http_client.cpp
  src/image_codec.cpp
)
target_include_directories(fourreel_common PUBLIC include)
ament_target_dependencies(fourreel_common sensor_msgs)
target_include_directories(fourreel_common PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(fourreel_common CURL::libcurl ${OpenCV_LIBRARIES})

# Node libraries can be linked into tests without bringing in main().
add_library(fourreel_camera_node STATIC src/camera_node.cpp)
ament_target_dependencies(fourreel_camera_node rclcpp sensor_msgs std_srvs)
target_link_libraries(fourreel_camera_node fourreel_common "${cpp_typesupport_target}")

add_library(fourreel_yolo_node STATIC src/yolo_node.cpp)
ament_target_dependencies(fourreel_yolo_node rclcpp sensor_msgs vision_msgs)
target_include_directories(fourreel_yolo_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(fourreel_yolo_node fourreel_common ${OpenCV_LIBRARIES})

# These executable names are used by ros2 run and the launch file.
add_executable(fourreel_cam src/camera_main.cpp)
target_link_libraries(fourreel_cam fourreel_camera_node)

add_executable(fourreel_yolo src/yolo_main.cpp)
target_link_libraries(fourreel_yolo fourreel_yolo_node)

install(TARGETS fourreel_cam fourreel_yolo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})

ament_package()
