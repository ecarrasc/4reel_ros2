#include <curl/curl.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "fourreel_camera/srv/get_camera_status.hpp"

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
  std::string error;
};

HttpResult get_url(const std::string &url)
{
  HttpResult result;
  CURL *curl = curl_easy_init();
  if (!curl) {
    result.error = "could not initialize libcurl";
    return result;
  }
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &result.body);
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, 2000L);
  const CURLcode code = curl_easy_perform(curl);
  if (code != CURLE_OK) result.error = curl_easy_strerror(code);
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &result.status);
  curl_easy_cleanup(curl);
  return result;
}

HttpResult post_capture(const std::string &url, bool enabled)
{
  HttpResult result;
  CURL *curl = curl_easy_init();
  if (!curl) { result.error = "could not initialize libcurl"; return result; }
  struct curl_slist *headers = nullptr;
  headers = curl_slist_append(headers, "X-4reel-control: 1");
  headers = curl_slist_append(headers, "Content-Type: application/x-www-form-urlencoded");
  const std::string fields = enabled ? "enabled=1&mode=depth" : "enabled=0";
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  curl_easy_setopt(curl, CURLOPT_POSTFIELDS, fields.c_str());
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &result.body);
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, 2000L);
  const CURLcode code = curl_easy_perform(curl);
  if (code != CURLE_OK) result.error = curl_easy_strerror(code);
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &result.status);
  curl_slist_free_all(headers);
  curl_easy_cleanup(curl);
  return result;
}

uint16_t u16(const std::vector<uint8_t> &b, size_t p) { return b[p] | (b[p + 1] << 8); }
uint32_t u32(const std::vector<uint8_t> &b, size_t p) {
  return b[p] | (b[p + 1] << 8) | (b[p + 2] << 16) | (b[p + 3] << 24);
}

bool decode_bmp(const std::vector<uint8_t> &b, sensor_msgs::msg::Image &msg)
{
  if (b.size() < 54 || b[0] != 'B' || b[1] != 'M') return false;
  const uint32_t offset = u32(b, 10);
  const int32_t width = static_cast<int32_t>(u32(b, 18));
  const int32_t signed_height = static_cast<int32_t>(u32(b, 22));
  const uint16_t bits = u16(b, 28);
  if (width <= 0 || signed_height == 0 || bits != 8) return false;
  const uint32_t height = static_cast<uint32_t>(std::abs(signed_height));
  const size_t stride = ((static_cast<size_t>(width) + 3) / 4) * 4;
  if (offset + stride * height > b.size()) return false;
  msg.width = width; msg.height = height; msg.encoding = "mono8";
  msg.is_bigendian = false; msg.step = width; msg.data.resize(width * height);
  for (uint32_t y = 0; y < height; ++y) {
    const uint32_t source_y = signed_height > 0 ? height - 1 - y : y;
    std::memcpy(msg.data.data() + y * width, b.data() + offset + source_y * stride, width);
  }
  return true;
}

bool decode_color_bmp(const std::vector<uint8_t> &b, sensor_msgs::msg::Image &msg)
{
  if (b.size() < 1078 || b[0] != 'B' || b[1] != 'M') return false;
  const uint32_t offset = u32(b, 10);
  const int32_t width = static_cast<int32_t>(u32(b, 18));
  const int32_t signed_height = static_cast<int32_t>(u32(b, 22));
  if (width <= 0 || signed_height == 0 || u16(b, 28) != 8) return false;
  const uint32_t height = static_cast<uint32_t>(std::abs(signed_height));
  const size_t stride = ((static_cast<size_t>(width) + 3) / 4) * 4;
  if (offset + stride * height > b.size()) return false;
  msg.width = width; msg.height = height; msg.encoding = "bgr8";
  msg.is_bigendian = false; msg.step = width * 3; msg.data.resize(width * height * 3);
  for (uint32_t y = 0; y < height; ++y) {
    const uint32_t source_y = signed_height > 0 ? height - 1 - y : y;
    for (int32_t x = 0; x < width; ++x) {
      const uint8_t index = b[offset + source_y * stride + x];
      const size_t palette = 54 + static_cast<size_t>(index) * 4;
      if (palette + 2 >= b.size()) return false;
      const size_t destination = (static_cast<size_t>(y) * width + x) * 3;
      msg.data[destination] = b[palette];
      msg.data[destination + 1] = b[palette + 1];
      msg.data[destination + 2] = b[palette + 2];
    }
  }
  return true;
}

bool decode_pgm(const std::vector<uint8_t> &b, sensor_msgs::msg::Image &msg)
{
  if (b.size() < 3 || b[0] != 'P' || b[1] != '5') return false;
  size_t p = 2;
  auto token = [&]() -> std::string {
    while (p < b.size() && (b[p] == ' ' || b[p] == '\n' || b[p] == '\r' || b[p] == '\t')) ++p;
    size_t start = p; while (p < b.size() && b[p] > ' ') ++p;
    return std::string(reinterpret_cast<const char *>(b.data() + start), p - start);
  };
  const std::string w = token(), h = token(), maxval = token();
  if (w.empty() || h.empty() || maxval != "65535") return false;
  // Consume the single whitespace delimiter after maxval. Do not skip
  // arbitrary whitespace here: the following bytes are binary depth data,
  // and a valid zero-valued depth sample is also <= ' '.
  if (p >= b.size() || b[p] > ' ') return false;
  ++p;
  const uint32_t width = std::stoul(w), height = std::stoul(h);
  if (p + width * height * 2 > b.size()) return false;
  msg.width = width; msg.height = height; msg.encoding = "16UC1";
  msg.is_bigendian = false; msg.step = width * 2; msg.data.resize(width * height * 2);
  for (size_t i = 0; i < width * height; ++i) {
    const uint16_t value = (b[p + 2*i] << 8) | b[p + 2*i + 1];
    msg.data[2*i] = value & 0xff; msg.data[2*i + 1] = value >> 8;
  }
  return true;
}

bool json_bool(const std::string &json, const std::string &key, bool fallback = false)
{
  const std::string needle = "\"" + key + "\":";
  const size_t position = json.find(needle);
  if (position == std::string::npos) return fallback;
  const size_t value = position + needle.size();
  if (json.compare(value, 4, "true") == 0) return true;
  if (json.compare(value, 5, "false") == 0) return false;
  return fallback;
}

}  // namespace

class FourreelCam final : public rclcpp::Node {
public:
  using Trigger = std_srvs::srv::Trigger;
  using GetCameraStatus = fourreel_camera::srv::GetCameraStatus;
  FourreelCam() : Node("fourreel_cam")
  {
    declare_parameter("camera_url", "http://192.168.77.1");
    declare_parameter("publish_rate", 5.0);
    const auto base = get_parameter("camera_url").as_string();
    left_ = create_publisher<sensor_msgs::msg::Image>("left/image_raw", 10);
    right_ = create_publisher<sensor_msgs::msg::Image>("right/image_raw", 10);
    depth_ = create_publisher<sensor_msgs::msg::Image>("depth/image_raw", 10);
    depth_color_ = create_publisher<sensor_msgs::msg::Image>("depth/image_color", 10);
    start_service_ = create_service<Trigger>("fourreel_cam/start", std::bind(
      &FourreelCam::start, this, std::placeholders::_1, std::placeholders::_2));
    stop_service_ = create_service<Trigger>("fourreel_cam/stop", std::bind(
      &FourreelCam::stop, this, std::placeholders::_1, std::placeholders::_2));
    status_service_ = create_service<GetCameraStatus>("fourreel_cam/status", std::bind(
      &FourreelCam::status, this, std::placeholders::_1, std::placeholders::_2));
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / get_parameter("publish_rate").as_double()),
      [this, base]() { publish_frames(base); });
  }

private:
  void start(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    const auto base = get_parameter("camera_url").as_string();
    auto r = post_capture(base + "/api/capture", true);
    res->success = r.status == 200;
    res->message.assign(r.body.begin(), r.body.end());
  }

  void stop(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    const auto r = post_capture(get_parameter("camera_url").as_string() + "/api/capture", false);
    res->success = r.status == 200;
    res->message.assign(r.body.begin(), r.body.end());
  }

  void status(const std::shared_ptr<GetCameraStatus::Request>,
              std::shared_ptr<GetCameraStatus::Response> res)
  {
    const auto r = get_url(get_parameter("camera_url").as_string() + "/api/status");
    res->success = r.status == 200;
    res->message.assign(r.body.begin(), r.body.end());
    if (res->success) {
      res->capturing = json_bool(res->message, "capture");
      res->detection_enabled = json_bool(res->message, "detection_enabled");
      res->detection_failed = json_bool(res->message, "detection_failed");
    }
  }

  void publish_frames(const std::string &base)
  {
    const auto stamp = now();
    auto publish_bmp = [&](const std::string &path, const auto &pub) {
      auto r = get_url(base + path); sensor_msgs::msg::Image msg;
      if (r.status == 200 && decode_bmp(r.body, msg)) { msg.header.stamp = stamp; msg.header.frame_id = path; pub->publish(msg); }
    };
    publish_bmp("/api/left.bmp", left_); publish_bmp("/api/right.bmp", right_);
    auto r = get_url(base + "/api/depth.pgm"); sensor_msgs::msg::Image msg;
    if (r.status == 200) {
      if (decode_pgm(r.body, msg)) {
        msg.header.stamp = stamp; msg.header.frame_id = "depth"; depth_->publish(msg);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Could not decode /api/depth.pgm (%zu bytes)", r.body.size());
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Depth request failed: HTTP %ld (%s)", r.status, r.error.c_str());
    }
    auto visual = get_url(base + "/api/depth.bmp");
    sensor_msgs::msg::Image color;
    if (visual.status == 200 && decode_color_bmp(visual.body, color)) {
      color.header.stamp = stamp; color.header.frame_id = "depth"; depth_color_->publish(color);
    }
  }
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_, right_, depth_, depth_color_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, stop_service_;
  rclcpp::Service<GetCameraStatus>::SharedPtr status_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) { curl_global_init(CURL_GLOBAL_DEFAULT); rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<FourreelCam>()); rclcpp::shutdown(); curl_global_cleanup(); return 0; }
