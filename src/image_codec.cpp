// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#include "fourreel_camera/image_codec.hpp"

#include <cmath>
#include <cstring>
#include <string>

#include <opencv2/imgcodecs.hpp>

namespace fourreel_camera
{
namespace
{
std::uint16_t u16(const std::vector<std::uint8_t> &bytes, size_t position)
{
  return bytes[position] | (bytes[position + 1] << 8);
}
std::uint32_t u32(const std::vector<std::uint8_t> &bytes, size_t position)
{
  return bytes[position] | (bytes[position + 1] << 8) | (bytes[position + 2] << 16) |
         (bytes[position + 3] << 24);
}
bool bmp_header(const std::vector<std::uint8_t> &bytes, std::uint32_t &offset, int32_t &width,
                int32_t &height, size_t &stride)
{
  if (bytes.size() < 54 || bytes[0] != 'B' || bytes[1] != 'M' || u16(bytes, 28) != 8) {
    return false;
  }
  offset = u32(bytes, 10);
  width = static_cast<int32_t>(u32(bytes, 18));
  height = static_cast<int32_t>(u32(bytes, 22));
  if (width <= 0 || height == 0) {
    return false;
  }
  // BMP rows are padded to a multiple of four bytes.
  stride = ((static_cast<size_t>(width) + 3) / 4) * 4;
  return offset + stride * static_cast<size_t>(std::abs(height)) <= bytes.size();
}
} // namespace

bool decode_mono_bmp(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image)
{
  std::uint32_t offset;
  int32_t width;
  int32_t height;
  size_t stride;
  if (!bmp_header(bytes, offset, width, height, stride)) {
    return false;
  }
  const auto h = static_cast<std::uint32_t>(std::abs(height));
  image.width = width;
  image.height = h;
  image.encoding = "mono8";
  image.is_bigendian = false;
  image.step = width;
  image.data.resize(static_cast<size_t>(width) * h);
  for (std::uint32_t y = 0; y < h; ++y) {
    const auto source_row = height > 0 ? h - 1 - y : y;
    std::memcpy(image.data.data() + y * width, bytes.data() + offset + source_row * stride,
                width);
  }
  return true;
}

bool decode_color_bmp(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image)
{
  std::uint32_t offset;
  int32_t width;
  int32_t height;
  size_t stride;
  if (bytes.size() < 1078 || !bmp_header(bytes, offset, width, height, stride)) {
    return false;
  }
  const auto h = static_cast<std::uint32_t>(std::abs(height));
  image.width = width;
  image.height = h;
  image.encoding = "bgr8";
  image.is_bigendian = false;
  image.step = width * 3;
  image.data.resize(static_cast<size_t>(width) * h * 3);
  for (std::uint32_t y = 0; y < h; ++y) {
    for (int32_t x = 0; x < width; ++x) {
      const auto source_row = height > 0 ? h - 1 - y : y;
      const size_t palette =
          54 + static_cast<size_t>(bytes[offset + source_row * stride + x]) * 4;
      if (palette + 2 >= bytes.size()) {
        return false;
      }
      const size_t destination = (static_cast<size_t>(y) * width + x) * 3;
      image.data[destination] = bytes[palette];
      image.data[destination + 1] = bytes[palette + 1];
      image.data[destination + 2] = bytes[palette + 2];
    }
  }
  return true;
}

bool decode_corrected_mono_bmp(const std::vector<std::uint8_t> &bytes,
                               sensor_msgs::msg::Image &image)
{
  std::uint32_t offset;
  int32_t width;
  int32_t height;
  size_t stride;
  if (bytes.size() < 1078 || !bmp_header(bytes, offset, width, height, stride) ||
      offset < 1078) {
    return false;
  }

  // RKOS stores its display correction in the grayscale BMP palette.
  // Apply that palette to each index while keeping a mono8 ROS image.
  const auto image_height = static_cast<std::uint32_t>(std::abs(height));
  image.width = width;
  image.height = image_height;
  image.encoding = "mono8";
  image.is_bigendian = false;
  image.step = width;
  image.data.resize(static_cast<size_t>(width) * image_height);

  for (std::uint32_t y = 0; y < image_height; ++y) {
    const auto source_row = height > 0 ? image_height - 1 - y : y;
    for (int32_t x = 0; x < width; ++x) {
      const auto index = bytes[offset + source_row * stride + x];
      image.data[static_cast<size_t>(y) * width + x] = bytes[54 + 4 * index];
    }
  }
  return true;
}

bool decode_opencv_mono_bmp(const std::vector<std::uint8_t> &bytes,
                            sensor_msgs::msg::Image &image)
{
  // OpenCV reads the indexed BMP and applies its grayscale palette.
  const cv::Mat decoded = cv::imdecode(bytes, cv::IMREAD_GRAYSCALE);
  if (decoded.empty() || decoded.type() != CV_8UC1) {
    return false;
  }

  image.width = decoded.cols;
  image.height = decoded.rows;
  image.encoding = "mono8";
  image.is_bigendian = false;
  image.step = decoded.step;
  image.data.assign(decoded.data, decoded.data + decoded.total());
  return true;
}

bool decode_depth_pgm(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image)
{
  if (bytes.size() < 3 || bytes[0] != 'P' || bytes[1] != '5') {
    return false;
  }
  size_t position = 2;
  auto token = [&]() {
    while (position < bytes.size() && bytes[position] <= ' ') {
      ++position;
    }
    size_t start = position;
    while (position < bytes.size() && bytes[position] > ' ') {
      ++position;
    }
    return std::string(reinterpret_cast<const char *>(bytes.data() + start), position - start);
  };
  const auto w = token(), h = token(), max = token();
  if (w.empty() || h.empty() || max != "65535" || position >= bytes.size() ||
      bytes[position] > ' ') {
    return false;
  }
  // Consume only the header delimiter. The first depth sample may be zero.
  ++position;
  const auto width = std::stoul(w), height = std::stoul(h);
  if (position + width * height * 2 > bytes.size()) {
    return false;
  }
  image.width = width;
  image.height = height;
  image.encoding = "16UC1";
  image.is_bigendian = false;
  image.step = width * 2;
  image.data.resize(width * height * 2);
  // PGM stores the high byte first. Our ROS image uses little-endian samples.
  for (size_t i = 0; i < width * height; ++i) {
    const auto sample = (bytes[position + 2 * i] << 8) | bytes[position + 2 * i + 1];
    image.data[2 * i] = sample;
    image.data[2 * i + 1] = sample >> 8;
  }
  return true;
}
} // namespace fourreel_camera
