// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#include "fourreel_camera/yolo_node.hpp"
#include "fourreel_camera/http_client.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include <opencv2/imgproc.hpp>

namespace fourreel_camera
{
namespace
{
constexpr int YOLO_IMAGE_WIDTH = 320;
constexpr int YOLO_IMAGE_HEIGHT = 200;
constexpr double RKOS_SCALE = 1000.0;

double number(const std::smatch &match, size_t index)
{
  return std::stod(match[index].str());
}

const char *coco_label(int class_id)
{
  static constexpr const char *labels[] = {"person",        "bicycle",      "car",
                                           "motorcycle",    "airplane",     "bus",
                                           "train",         "truck",        "boat",
                                           "traffic light", "fire hydrant", "stop sign",
                                           "parking meter", "bench",        "bird",
                                           "cat",           "dog",          "horse",
                                           "sheep",         "cow",          "elephant",
                                           "bear",          "zebra",        "giraffe",
                                           "backpack",      "umbrella",     "handbag",
                                           "tie",           "suitcase",     "frisbee",
                                           "skis",          "snowboard",    "sports ball",
                                           "kite",          "baseball bat", "baseball glove",
                                           "skateboard",    "surfboard",    "tennis racket",
                                           "bottle",        "wine glass",   "cup",
                                           "fork",          "knife",        "spoon",
                                           "bowl",          "banana",       "apple",
                                           "sandwich",      "orange",       "broccoli",
                                           "carrot",        "hot dog",      "pizza",
                                           "donut",         "cake",         "chair",
                                           "couch",         "potted plant", "bed",
                                           "dining table",  "toilet",       "tv",
                                           "laptop",        "mouse",        "remote",
                                           "keyboard",      "cell phone",   "microwave",
                                           "oven",          "toaster",      "sink",
                                           "refrigerator",  "book",         "clock",
                                           "vase",          "scissors",     "teddy bear",
                                           "hair drier",    "toothbrush"};
  return class_id >= 0 && class_id < 80 ? labels[class_id] : "unknown";
}

} // namespace

YoloNode::YoloNode() : Node("fourreel_yolo")
{
  declare_parameter("camera_url", "http://192.168.77.1");
  declare_parameter("poll_rate", 5.0);
  detections_publisher_ =
      create_publisher<vision_msgs::msg::Detection2DArray>("yolo/detections", 10);
  left_annotated_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("yolo/left/image_annotated", 10);
  right_annotated_publisher_ =
      create_publisher<sensor_msgs::msg::Image>("yolo/right/image_annotated", 10);
  left_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "left/image_raw", 10, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        left_image_ = msg;
      });
  right_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "right/image_raw", 10, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        right_image_ = msg;
      });
  timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / get_parameter("poll_rate").as_double()), [this]() {
        poll_detections();
      });
}

void YoloNode::poll_detections()
{
  // The response starts with a mono8 image followed by the JSON detections.
  constexpr size_t image_bytes = YOLO_IMAGE_WIDTH * YOLO_IMAGE_HEIGHT;
  const auto base = get_parameter("camera_url").as_string();
  const auto result = HttpClient(base).get("/api/detections");
  if (result.status_code == 204) {
    return;
  }
  if (result.status_code != 200 || result.body.size() <= image_bytes) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "YOLO request returned HTTP %ld with %zu bytes", result.status_code,
                         result.body.size());
    return;
  }

  const std::string json(result.body.begin() + image_bytes, result.body.end());
  publish_detections(parse_detections(json));
}

YoloNode::DetectionFrame YoloNode::parse_detections(const std::string &json)
{
  DetectionFrame frame;
  auto &output = frame.message;
  output.header.stamp = now();
  output.header.frame_id = "left_camera";

  // RKOS emits one object per JSON entry. Bounds and confidence use a 0-1000 scale.
  static const std::regex item(
      R"(\{"class_id":([0-9]+),"confidence":([0-9]+),"bounds":\[([0-9]+),([0-9]+),([0-9]+),([0-9]+)\]\})");

  for (std::sregex_iterator it(json.begin(), json.end(), item), end; it != end; ++it) {
    const auto &match = *it;
    vision_msgs::msg::Detection2D detection;
    const double left = number(match, 3) / RKOS_SCALE;
    const double top = number(match, 4) / RKOS_SCALE;
    const double right = number(match, 5) / RKOS_SCALE;
    const double bottom = number(match, 6) / RKOS_SCALE;
    detection.bbox.center.position.x = (left + right) * 0.5 * YOLO_IMAGE_WIDTH;
    detection.bbox.center.position.y = (top + bottom) * 0.5 * YOLO_IMAGE_HEIGHT;
    detection.bbox.size_x = (right - left) * YOLO_IMAGE_WIDTH;
    detection.bbox.size_y = (bottom - top) * YOLO_IMAGE_HEIGHT;
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
    hypothesis.hypothesis.class_id = match[1].str();
    hypothesis.hypothesis.score = number(match, 2) / RKOS_SCALE;
    detection.results.push_back(hypothesis);
    output.detections.push_back(detection);
    frame.boxes.emplace_back(static_cast<int>(left * YOLO_IMAGE_WIDTH),
                             static_cast<int>(top * YOLO_IMAGE_HEIGHT),
                             static_cast<int>((right - left) * YOLO_IMAGE_WIDTH),
                             static_cast<int>((bottom - top) * YOLO_IMAGE_HEIGHT));
    std::ostringstream confidence;
    confidence << std::fixed << std::setprecision(1) << number(match, 2) / 10.0;
    frame.labels.push_back(std::string(coco_label(std::stoi(match[1].str()))) + " " +
                           confidence.str() + "%");
  }
  return frame;
}

void YoloNode::publish_detections(const DetectionFrame &frame)
{
  detections_publisher_->publish(frame.message);
  // RKOS detects on the left camera only. Both overlays use the same boxes.
  publish_annotated_image(left_image_, left_annotated_publisher_, frame);
  publish_annotated_image(right_image_, right_annotated_publisher_, frame);
}

void YoloNode::publish_annotated_image(const Image::ConstSharedPtr &input,
                                       const ImagePublisher &publisher,
                                       const DetectionFrame &frame)
{
  if (!input || input->encoding != "mono8" || input->step < input->width) {
    return;
  }
  cv::Mat gray(input->height, input->width, CV_8UC1, const_cast<uint8_t *>(input->data.data()),
               input->step);
  cv::Mat color;
  cv::cvtColor(gray, color, cv::COLOR_GRAY2BGR);
  const double sx = static_cast<double>(input->width) / YOLO_IMAGE_WIDTH;
  const double sy = static_cast<double>(input->height) / YOLO_IMAGE_HEIGHT;
  for (size_t i = 0; i < frame.boxes.size(); ++i) {
    cv::Rect box(static_cast<int>(frame.boxes[i].x * sx),
                 static_cast<int>(frame.boxes[i].y * sy),
                 static_cast<int>(frame.boxes[i].width * sx),
                 static_cast<int>(frame.boxes[i].height * sy));
    box &= cv::Rect(0, 0, color.cols, color.rows);
    if (box.width <= 0 || box.height <= 0) {
      continue;
    }
    cv::rectangle(color, box, cv::Scalar(0, 255, 0), 1);
    int baseline = 0;
    const cv::Size text_size =
        cv::getTextSize(frame.labels[i], cv::FONT_HERSHEY_SIMPLEX, 0.35, 1, &baseline);
    const int label_x = box.x;
    const int label_y = std::max(text_size.height + baseline, box.y);
    cv::rectangle(color, cv::Point(label_x, label_y - text_size.height - baseline),
                  cv::Point(label_x + text_size.width, label_y), cv::Scalar(0, 255, 0),
                  cv::FILLED);
    cv::putText(color, frame.labels[i], cv::Point(label_x, label_y - baseline),
                cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
  }
  auto output = std::make_unique<sensor_msgs::msg::Image>();
  output->header = input->header;
  output->encoding = "bgr8";
  output->is_bigendian = false;
  output->height = color.rows;
  output->width = color.cols;
  output->step = color.cols * 3;
  output->data.assign(color.data, color.data + color.total() * color.elemSize());
  publisher->publish(std::move(output));
}

} // namespace fourreel_camera
