// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#pragma once

#include "fourreel_camera/http_client.hpp"
#include "fourreel_camera/srv/get_camera_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <memory>
#include <string>

namespace fourreel_camera
{
class CameraNode final : public rclcpp::Node
{
public:
  CameraNode();

private:
  using Image = sensor_msgs::msg::Image;
  using ImagePublisher = rclcpp::Publisher<Image>::SharedPtr;
  using Trigger = std_srvs::srv::Trigger;
  using GetCameraStatus = srv::GetCameraStatus;

  void start_camera(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);
  void stop_camera(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);
  void get_camera_status(GetCameraStatus::Request::SharedPtr,
                         GetCameraStatus::Response::SharedPtr response);

  void publish_images();
  void publish_mono_image(const HttpClient &client, const rclcpp::Time &stamp,
                          const std::string &path, const ImagePublisher &raw_publisher,
                          const ImagePublisher &manual_publisher,
                          const ImagePublisher &opencv_publisher);
  void publish_depth_image(const HttpClient &client, const rclcpp::Time &stamp);
  void publish_color_depth_image(const HttpClient &client, const rclcpp::Time &stamp);

  ImagePublisher left_image_publisher_;
  ImagePublisher right_image_publisher_;
  ImagePublisher left_corrected_image_publisher_;
  ImagePublisher right_corrected_image_publisher_;
  ImagePublisher left_opencv_image_publisher_;
  ImagePublisher right_opencv_image_publisher_;
  ImagePublisher depth_image_publisher_;
  ImagePublisher depth_color_image_publisher_;
  rclcpp::Service<Trigger>::SharedPtr start_service_;
  rclcpp::Service<Trigger>::SharedPtr stop_service_;
  rclcpp::Service<GetCameraStatus>::SharedPtr camera_status_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace fourreel_camera
