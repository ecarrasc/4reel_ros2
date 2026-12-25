// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include <memory>
#include <opencv2/core/types.hpp>
#include <string>
#include <vector>

namespace fourreel_camera
{
class YoloNode final : public rclcpp::Node
{
public:
  YoloNode();

private:
  using Image = sensor_msgs::msg::Image;
  using ImagePublisher = rclcpp::Publisher<Image>::SharedPtr;
  struct DetectionFrame {
    vision_msgs::msg::Detection2DArray message;
    std::vector<cv::Rect> boxes;
    std::vector<std::string> labels;
  };

  void poll_detections();
  DetectionFrame parse_detections(const std::string &json);
  void publish_detections(const DetectionFrame &frame);
  void publish_annotated_image(const Image::ConstSharedPtr &input,
                               const ImagePublisher &publisher, const DetectionFrame &frame);

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_publisher_;
  ImagePublisher left_annotated_publisher_;
  ImagePublisher right_annotated_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr right_subscription_;
  sensor_msgs::msg::Image::ConstSharedPtr left_image_;
  sensor_msgs::msg::Image::ConstSharedPtr right_image_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace fourreel_camera
