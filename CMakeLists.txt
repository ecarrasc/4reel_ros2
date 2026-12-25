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

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetCameraStatus.srv"
)

ament_export_dependencies(rosidl_default_runtime)

add_executable(fourreel_cam src/fourreel_cam.cpp)
ament_target_dependencies(fourreel_cam rclcpp sensor_msgs std_msgs std_srvs)
target_link_libraries(fourreel_cam CURL::libcurl)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(fourreel_cam "${cpp_typesupport_target}")

add_executable(fourreel_yolo src/fourreel_yolo.cpp)
ament_target_dependencies(fourreel_yolo rclcpp vision_msgs sensor_msgs)
target_include_directories(fourreel_yolo PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(fourreel_yolo CURL::libcurl ${OpenCV_LIBRARIES})

install(TARGETS fourreel_cam
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS fourreel_yolo
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
