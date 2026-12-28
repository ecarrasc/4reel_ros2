// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <vector>

#include "sensor_msgs/msg/image.hpp"

namespace fourreel_camera
{

bool decode_mono_bmp(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image);
bool decode_corrected_mono_bmp(const std::vector<std::uint8_t> &bytes,
                               sensor_msgs::msg::Image &image);
bool decode_opencv_mono_bmp(const std::vector<std::uint8_t> &bytes,
                            sensor_msgs::msg::Image &image);
bool decode_color_bmp(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image);
bool decode_depth_pgm(const std::vector<std::uint8_t> &bytes, sensor_msgs::msg::Image &image);

} // namespace fourreel_camera
