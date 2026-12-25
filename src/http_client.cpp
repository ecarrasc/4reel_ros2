// SPDX-FileCopyrightText: 2026 Edgar Carrasco
// SPDX-License-Identifier: MIT

#include "fourreel_camera/http_client.hpp"

#include <cstring>
#include <curl/curl.h>
#include <utility>

namespace fourreel_camera
{
namespace
{

// libcurl may deliver a single response in several chunks.
size_t write_callback(char *ptr, size_t size, size_t count, void *userdata)
{
  auto *body = static_cast<std::vector<std::uint8_t> *>(userdata);
  body->insert(body->end(), ptr, ptr + size * count);
  return size * count;
}

HttpResponse request(const std::string &url, const char *method, const std::string &body,
                     const std::vector<std::string> &extra_headers)
{
  HttpResponse response;
  CURL *curl = curl_easy_init();
  if (!curl) {
    response.error = "could not initialize libcurl";
    return response;
  }
  curl_slist *headers = nullptr;
  for (const auto &header : extra_headers) {
    headers = curl_slist_append(headers, header.c_str());
  }
  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_CUSTOMREQUEST, method);
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  if (std::strcmp(method, "POST") == 0) {
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str());
  }
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response.body);
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, 2000L);
  const auto code = curl_easy_perform(curl);
  if (code != CURLE_OK) {
    response.error = curl_easy_strerror(code);
  }
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &response.status_code);
  curl_slist_free_all(headers);
  curl_easy_cleanup(curl);
  return response;
}

} // namespace

HttpClient::HttpClient(std::string base_url) : base_url_(std::move(base_url))
{
}

HttpResponse HttpClient::get(const std::string &path) const
{
  return request(base_url_ + path, "GET", {}, {});
}

HttpResponse HttpClient::post(const std::string &path, const std::string &body,
                              const std::vector<std::string> &headers) const
{
  return request(base_url_ + path, "POST", body, headers);
}

} // namespace fourreel_camera
