// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#include "fourreel_camera/camera_node.hpp"
#include "fourreel_camera/http_client.hpp"
#include "fourreel_camera/image_codec.hpp"

#include <chrono>
#include <functional>

namespace fourreel_camera
{
namespace
{
HttpResponse post_capture(const std::string &base, bool enabled)
{
  return HttpClient(base).post(
      "/api/capture", enabled ? "enabled=1&mode=depth" : "enabled=0",
      {"X-4reel-control: 1", "Content-Type: application/x-www-form-urlencoded"});
}

bool json_bool(const std::string &json, const std::string &key, bool fallback = false)
{
  const std::string needle = "\"" + key + "\":";
  const size_t position = json.find(needle);
  if (position == std::string::npos) {
    return fallback;
  }
  const size_t value = position + needle.size();
  if (json.compare(value, 4, "true") == 0) {
    return true;
  }
  if (json.compare(value, 5, "false") == 0) {
    return false;
  }
  return fallback;
}

} // namespace

CameraNode::CameraNode() : Node("fourreel_cam")
{
  declare_parameter("camera_url", "http://192.168.77.1");
  declare_parameter("publish_rate", 5.0);
  left_image_publisher_ = create_publisher<sensor_msgs::msg::Image>("left/image_raw", 10);
  right_image_publisher_ = create_publisher<sensor_msgs::msg::Image>("right/image_raw", 10);
  left_corrected_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("left/image_corrected", 10);
  right_corrected_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("right/image_corrected", 10);
  left_opencv_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("left/image_opencv", 10);
  right_opencv_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("right/image_opencv", 10);
  depth_image_publisher_ = create_publisher<sensor_msgs::msg::Image>("depth/image_raw", 10);
  depth_color_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("depth/image_color", 10);
  start_service_ = create_service<Trigger>(
      "fourreel_cam/start",
      std::bind(&CameraNode::start_camera, this, std::placeholders::_1, std::placeholders::_2));
  stop_service_ = create_service<Trigger>(
      "fourreel_cam/stop",
      std::bind(&CameraNode::stop_camera, this, std::placeholders::_1, std::placeholders::_2));
  camera_status_service_ = create_service<GetCameraStatus>(
      "fourreel_cam/status", std::bind(&CameraNode::get_camera_status, this,
                                       std::placeholders::_1, std::placeholders::_2));
  timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / get_parameter("publish_rate").as_double()), [this]() {
        publish_images();
      });
}

void CameraNode::start_camera(const std::shared_ptr<Trigger::Request>,
                              std::shared_ptr<Trigger::Response> response)
{
  const auto base = get_parameter("camera_url").as_string();
  auto http_response = post_capture(base, true);
  response->success = http_response.status_code == 200;
  response->message.assign(http_response.body.begin(), http_response.body.end());
}

void CameraNode::stop_camera(const std::shared_ptr<Trigger::Request>,
                             std::shared_ptr<Trigger::Response> response)
{
  const auto http_response = post_capture(get_parameter("camera_url").as_string(), false);
  response->success = http_response.status_code == 200;
  response->message.assign(http_response.body.begin(), http_response.body.end());
}

void CameraNode::get_camera_status(const std::shared_ptr<GetCameraStatus::Request>,
                                   std::shared_ptr<GetCameraStatus::Response> response)
{
  const auto http_response =
      HttpClient(get_parameter("camera_url").as_string()).get("/api/status");
  response->success = http_response.status_code == 200;
  response->message.assign(http_response.body.begin(), http_response.body.end());
  if (response->success) {
    response->capturing = json_bool(response->message, "capture");
    response->detection_enabled = json_bool(response->message, "detection_enabled");
    response->detection_failed = json_bool(response->message, "detection_failed");
  }
}

void CameraNode::publish_images()
{
  const HttpClient client(get_parameter("camera_url").as_string());
  // The timestamp identifies the polling cycle. Each image has its own HTTP request.
  const auto stamp = now();
  publish_mono_image(client, stamp, "/api/left.bmp", left_image_publisher_,
                     left_corrected_image_publisher_, left_opencv_image_publisher_);
  publish_mono_image(client, stamp, "/api/right.bmp", right_image_publisher_,
                     right_corrected_image_publisher_, right_opencv_image_publisher_);
  publish_depth_image(client, stamp);
  publish_color_depth_image(client, stamp);
}

void CameraNode::publish_mono_image(const HttpClient &client, const rclcpp::Time &stamp,
                                    const std::string &path,
                                    const ImagePublisher &raw_publisher,
                                    const ImagePublisher &manual_publisher,
                                    const ImagePublisher &opencv_publisher)
{
  const auto http_response = client.get(path);
  if (http_response.status_code != 200) {
    return;
  }

  Image raw_image;
  if (decode_mono_bmp(http_response.body, raw_image)) {
    raw_image.header.stamp = stamp;
    raw_image.header.frame_id = path;
    raw_publisher->publish(raw_image);
  }

  if (manual_publisher->get_subscription_count() > 0) {
    Image corrected_image;
    if (decode_corrected_mono_bmp(http_response.body, corrected_image)) {
      corrected_image.header.stamp = stamp;
      corrected_image.header.frame_id = path;
      manual_publisher->publish(corrected_image);
    }
  }

  if (opencv_publisher->get_subscription_count() > 0) {
    Image opencv_image;
    if (decode_opencv_mono_bmp(http_response.body, opencv_image)) {
      opencv_image.header.stamp = stamp;
      opencv_image.header.frame_id = path;
      opencv_publisher->publish(opencv_image);
    }
  }
}

void CameraNode::publish_depth_image(const HttpClient &client, const rclcpp::Time &stamp)
{
  // Each nonzero sample is a distance in millimetres.
  const auto http_response = client.get("/api/depth.pgm");
  sensor_msgs::msg::Image image;
  if (http_response.status_code == 200) {
    if (decode_depth_pgm(http_response.body, image)) {
      image.header.stamp = stamp;
      image.header.frame_id = "depth";
      depth_image_publisher_->publish(image);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Could not decode /api/depth.pgm (%zu bytes)",
                           http_response.body.size());
    }
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Depth request failed: HTTP %ld (%s)", http_response.status_code,
                         http_response.error.c_str());
  }
}

void CameraNode::publish_color_depth_image(const HttpClient &client, const rclcpp::Time &stamp)
{
  const auto visual = client.get("/api/depth.bmp");
  sensor_msgs::msg::Image color;
  if (visual.status_code == 200 && decode_color_bmp(visual.body, color)) {
    color.header.stamp = stamp;
    color.header.frame_id = "depth";
    depth_color_image_publisher_->publish(color);
  }
}
} // namespace fourreel_camera
