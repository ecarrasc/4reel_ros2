// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace fourreel_camera
{

struct HttpResponse {
  long status_code{0};
  std::vector<std::uint8_t> body;
  std::string error;
};

class HttpClient
{
public:
  explicit HttpClient(std::string base_url);

  HttpResponse get(const std::string &path) const;
  HttpResponse post(const std::string &path, const std::string &body,
                    const std::vector<std::string> &headers = {}) const;

private:
  std::string base_url_;
};

} // namespace fourreel_camera
