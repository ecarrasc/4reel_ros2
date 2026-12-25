// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#include "fourreel_camera/camera_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include <curl/curl.h>
#include <memory>

int main(int argc, char **argv)
{
  curl_global_init(CURL_GLOBAL_DEFAULT);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fourreel_camera::CameraNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  curl_global_cleanup();
  return 0;
}
