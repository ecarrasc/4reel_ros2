#include <curl/curl.h>

#include <chrono>
#include <algorithm>
#include <cstdint>
#include <regex>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace {

size_t write_callback(char *ptr, size_t size, size_t count, void *userdata)
{
  auto *data = static_cast<std::vector<uint8_t> *>(userdata);
  data->insert(data->end(), ptr, ptr + size * count);
  return size * count;
}

struct HttpResult {
  long status{0};
  std::vector<uint8_t> body;
};

HttpResult get_url(const std::string &url)
{
  HttpResult result;
  CURL *curl = curl_easy_init();
  if (!curl) return result;
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &result.body);
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, 1500L);
  curl_easy_perform(curl);
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &result.status);
  curl_easy_cleanup(curl);
  return result;
}

double number(const std::smatch &match, size_t index)
{
  return std::stod(match[index].str());
}

const char *coco_label(int class_id)
{
  static constexpr const char *labels[] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog",
    "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
    "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
    "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich",
    "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book",
    "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"
  };
  return class_id >= 0 && class_id < 80 ? labels[class_id] : "unknown";
}

}  // namespace

class FourreelYolo final : public rclcpp::Node {
public:
  FourreelYolo() : Node("fourreel_yolo")
  {
    declare_parameter("camera_url", "http://192.168.77.1");
    declare_parameter("poll_rate", 5.0);
    detections_ = create_publisher<vision_msgs::msg::Detection2DArray>(
      "yolo/detections", 10);
    left_annotated_ = create_publisher<sensor_msgs::msg::Image>("yolo/left/image_annotated", 10);
    right_annotated_ = create_publisher<sensor_msgs::msg::Image>("yolo/right/image_annotated", 10);
    left_sub_ = create_subscription<sensor_msgs::msg::Image>("left/image_raw", 10,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { left_image_ = msg; });
    right_sub_ = create_subscription<sensor_msgs::msg::Image>("right/image_raw", 10,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { right_image_ = msg; });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / get_parameter("poll_rate").as_double()),
      [this]() { poll(); });
  }

private:
  void poll()
  {
    constexpr size_t image_bytes = 320 * 200;
    const auto base = get_parameter("camera_url").as_string();
    const auto result = get_url(base + "/api/detections");
    if (result.status == 204) return;
    if (result.status != 200 || result.body.size() <= image_bytes) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "YOLO request returned HTTP %ld with %zu bytes", result.status, result.body.size());
      return;
    }

    const std::string json(result.body.begin() + image_bytes, result.body.end());
    vision_msgs::msg::Detection2DArray output;
    output.header.stamp = now();
    output.header.frame_id = "left_camera";

    // RKOS emits one object per JSON entry. Bounds and confidence use a 0-1000 scale.
    const std::regex item(
      R"(\{"class_id":([0-9]+),"confidence":([0-9]+),"bounds":\[([0-9]+),([0-9]+),([0-9]+),([0-9]+)\]\})");
    std::vector<cv::Rect> boxes;
    std::vector<std::string> labels;
    for (std::sregex_iterator it(json.begin(), json.end(), item), end; it != end; ++it) {
      const auto &match = *it;
      vision_msgs::msg::Detection2D detection;
      const double left = number(match, 3) / 1000.0;
      const double top = number(match, 4) / 1000.0;
      const double right = number(match, 5) / 1000.0;
      const double bottom = number(match, 6) / 1000.0;
      detection.bbox.center.position.x = (left + right) * 0.5 * 320.0;
      detection.bbox.center.position.y = (top + bottom) * 0.5 * 200.0;
      detection.bbox.size_x = (right - left) * 320.0;
      detection.bbox.size_y = (bottom - top) * 200.0;
      vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
      hypothesis.hypothesis.class_id = match[1].str();
      hypothesis.hypothesis.score = number(match, 2) / 1000.0;
      detection.results.push_back(hypothesis);
      output.detections.push_back(detection);
      boxes.emplace_back(static_cast<int>(left * 320.0), static_cast<int>(top * 200.0),
                         static_cast<int>((right - left) * 320.0), static_cast<int>((bottom - top) * 200.0));
      std::ostringstream confidence;
      confidence << std::fixed << std::setprecision(1) << number(match, 2) / 10.0;
      labels.push_back(std::string(coco_label(std::stoi(match[1].str()))) + " " +
                       confidence.str() + "%");
    }
    detections_->publish(output);
    publish_annotated(left_image_, left_annotated_, boxes, labels);
    publish_annotated(right_image_, right_annotated_, boxes, labels);
  }

  void publish_annotated(const sensor_msgs::msg::Image::ConstSharedPtr &input,
                         const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr &publisher,
                         const std::vector<cv::Rect> &boxes,
                         const std::vector<std::string> &labels)
  {
    if (!input || input->encoding != "mono8" || input->step < input->width) return;
    cv::Mat gray(input->height, input->width, CV_8UC1,
                 const_cast<uint8_t *>(input->data.data()), input->step);
    cv::Mat color;
    cv::cvtColor(gray, color, cv::COLOR_GRAY2BGR);
    const double sx = static_cast<double>(input->width) / 320.0;
    const double sy = static_cast<double>(input->height) / 200.0;
    for (size_t i = 0; i < boxes.size(); ++i) {
      cv::Rect box(
        static_cast<int>(boxes[i].x * sx), static_cast<int>(boxes[i].y * sy),
        static_cast<int>(boxes[i].width * sx), static_cast<int>(boxes[i].height * sy));
      box &= cv::Rect(0, 0, color.cols, color.rows);
      if (box.width <= 0 || box.height <= 0) continue;
      cv::rectangle(color, box, cv::Scalar(0, 255, 0), 1);
      int baseline = 0;
      const cv::Size text_size = cv::getTextSize(
        labels[i], cv::FONT_HERSHEY_SIMPLEX, 0.35, 1, &baseline);
      const int label_x = box.x;
      const int label_y = std::max(text_size.height + baseline, box.y);
      cv::rectangle(color,
                    cv::Point(label_x, label_y - text_size.height - baseline),
                    cv::Point(label_x + text_size.width, label_y),
                    cv::Scalar(0, 255, 0), cv::FILLED);
      cv::putText(color, labels[i], cv::Point(label_x, label_y - baseline),
                  cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    }
    auto output = std::make_unique<sensor_msgs::msg::Image>();
    output->header = input->header;
    output->encoding = "bgr8"; output->is_bigendian = false;
    output->height = color.rows; output->width = color.cols; output->step = color.cols * 3;
    output->data.assign(color.data, color.data + color.total() * color.elemSize());
    publisher->publish(std::move(output));
  }

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_annotated_, right_annotated_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub_, right_sub_;
  sensor_msgs::msg::Image::ConstSharedPtr left_image_, right_image_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  curl_global_init(CURL_GLOBAL_DEFAULT);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FourreelYolo>());
  rclcpp::shutdown();
  curl_global_cleanup();
  return 0;
}
