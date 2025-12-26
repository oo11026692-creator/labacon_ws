// Copyright 2023 Australian Robotics Supplies & Technology
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <iomanip>
#include <stdexcept>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <curl/curl.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "rtcm_msgs/msg/message.hpp"

#include "ntrip_client_node/visibility_control.h"

using namespace std::chrono_literals;

namespace ublox_dgnss
{

namespace
{
constexpr double kSecondsPerMinute = 60.0;

struct NmeaCoordinate
{
  std::string value;
  char hemisphere;
};

std::string base64_encode(const std::string & input)
{
  static const char table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  std::string output;
  output.reserve(((input.size() + 2) / 3) * 4);

  size_t i = 0;
  while (i + 2 < input.size()) {
    unsigned int combined = (static_cast<unsigned int>(input[i]) << 16) |
      (static_cast<unsigned int>(input[i + 1]) << 8) |
      static_cast<unsigned int>(input[i + 2]);

    output.push_back(table[(combined >> 18) & 0x3F]);
    output.push_back(table[(combined >> 12) & 0x3F]);
    output.push_back(table[(combined >> 6) & 0x3F]);
    output.push_back(table[combined & 0x3F]);
    i += 3;
  }

  if (i < input.size()) {
    unsigned int combined = static_cast<unsigned int>(input[i]) << 16;
    output.push_back(table[(combined >> 18) & 0x3F]);

    if (i + 1 < input.size()) {
      combined |= static_cast<unsigned int>(input[i + 1]) << 8;
      output.push_back(table[(combined >> 12) & 0x3F]);
      output.push_back(table[(combined >> 6) & 0x3F]);
      output.push_back('=');
    } else {
      output.push_back(table[(combined >> 12) & 0x3F]);
      output.push_back('=');
      output.push_back('=');
    }
  }

  return output;
}

uint8_t nmea_checksum(const std::string & sentence_body)
{
  uint8_t checksum = 0U;
  for (const auto & ch : sentence_body) {
    checksum ^= static_cast<uint8_t>(ch);
  }
  return checksum;
}

NmeaCoordinate format_latitude(double latitude_deg)
{
  NmeaCoordinate result;
  result.hemisphere = latitude_deg >= 0.0 ? 'N' : 'S';
  double abs_lat = std::fabs(latitude_deg);
  int degrees = static_cast<int>(abs_lat);
  double minutes = (abs_lat - static_cast<double>(degrees)) * kSecondsPerMinute;

  std::ostringstream degrees_stream;
  degrees_stream << std::setw(2) << std::setfill('0') << degrees;

  std::ostringstream minutes_stream;
  minutes_stream << std::fixed << std::setprecision(4) << minutes;
  std::string minutes_str = minutes_stream.str();
  if (minutes < 10.0) {
    minutes_str = "0" + minutes_str;
  }

  result.value = degrees_stream.str() + minutes_str;
  return result;
}

NmeaCoordinate format_longitude(double longitude_deg)
{
  NmeaCoordinate result;
  result.hemisphere = longitude_deg >= 0.0 ? 'E' : 'W';
  double abs_lon = std::fabs(longitude_deg);
  int degrees = static_cast<int>(abs_lon);
  double minutes = (abs_lon - static_cast<double>(degrees)) * kSecondsPerMinute;

  std::ostringstream degrees_stream;
  degrees_stream << std::setw(3) << std::setfill('0') << degrees;

  std::ostringstream minutes_stream;
  minutes_stream << std::fixed << std::setprecision(4) << minutes;
  std::string minutes_str = minutes_stream.str();
  if (minutes < 10.0) {
    minutes_str = "0" + minutes_str;
  }

  result.value = degrees_stream.str() + minutes_str;
  return result;
}

std::string utc_time_hhmmss()
{
  const auto now = std::chrono::system_clock::now();
  const auto now_seconds = std::chrono::time_point_cast<std::chrono::seconds>(now);
  const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(now - now_seconds);

  std::time_t time_now = std::chrono::system_clock::to_time_t(now);
  std::tm tm_utc = *std::gmtime(&time_now);

  std::ostringstream stream;
  stream << std::setfill('0')
         << std::setw(2) << tm_utc.tm_hour
         << std::setw(2) << tm_utc.tm_min
         << std::setw(2) << tm_utc.tm_sec
         << '.' << std::setw(2) << (milliseconds.count() / 10);
  return stream.str();
}

bool starts_with_case_insensitive(const std::string & text, const std::string & prefix)
{
  if (text.size() < prefix.size()) {
    return false;
  }
  for (size_t i = 0; i < prefix.size(); ++i) {
    if (std::toupper(text[i]) != std::toupper(prefix[i])) {
      return false;
    }
  }
  return true;
}
}  // namespace

class NTRIPClientNode : public rclcpp::Node
{
public:
  NTRIP_CLIENT_NODE_PUBLIC
  explicit NTRIPClientNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("ntrip_client", options)
  {
    RCLCPP_INFO(this->get_logger(), "starting %s", this->get_name());

    curl_global_init(CURL_GLOBAL_DEFAULT);
    curl_handle_ = curl_easy_init();
    if (curl_handle_ == nullptr) {
      throw std::runtime_error("Failed to create CURL handle");
    }

    use_https_ = declare_parameter("use_https", false);
    host_ = declare_parameter("host", "ntrip.data.gnss.ga.gov.au");
    port_ = declare_parameter("port", 443);
    mountpoint_ = declare_parameter("mountpoint", "MBCH00AUS0");
    username_ = declare_parameter("username", "noname");
    password_ = declare_parameter("password", "password");
    const std::string log_level = declare_parameter("log_level", "INFO");
    const char * logger_name = this->get_logger().get_name();
    auto set_logger_level = [this, logger_name](int severity) {
      const rcutils_ret_t rc = rcutils_logging_set_logger_level(logger_name, severity);
      if (rc != RCUTILS_RET_OK) {
        RCLCPP_WARN(
          this->get_logger(), "Failed to set logger level (rc=%d)", static_cast<int>(rc));
      }
    };
    maxage_conn_ = declare_parameter("maxage_conn", 30);

    gga_topic_ = declare_parameter("gga_topic", std::string("/fix"));
    gga_interval_sec_ = declare_parameter("gga_interval", 1.0);
    gga_require_fix_ = declare_parameter("gga_require_fix", false);
    gga_default_lat_ = declare_parameter("gga_default_lat", 0.0);
    gga_default_lon_ = declare_parameter("gga_default_lon", 0.0);
    gga_default_alt_ = declare_parameter("gga_default_alt", 0.0);
    gga_default_satellites_ = declare_parameter("gga_default_satellites", 12);
    gga_default_hdop_ = declare_parameter("gga_default_hdop", 1.0);
    gga_quality_fix_ = declare_parameter("gga_quality_fix", 1);
    gga_quality_no_fix_ = declare_parameter("gga_quality_no_fix", 0);
    gga_geoid_separation_ = declare_parameter("gga_geoid_separation", 0.0);
    gga_talker_id_ = declare_parameter("gga_talker_id", std::string("GP"));

    if (gga_interval_sec_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "gga_interval must be > 0. Using 10s.");
      gga_interval_sec_ = 10.0;
    }

    if (log_level == "DEBUG") {
      set_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
    } else if (log_level == "WARN") {
      set_logger_level(RCUTILS_LOG_SEVERITY_WARN);
    } else if (log_level == "ERROR") {
      set_logger_level(RCUTILS_LOG_SEVERITY_ERROR);
    }

    std::string url = ConnectionUrl();
    RCLCPP_INFO(this->get_logger(), "ntrip connection url: '%s'", url.c_str());

    rtcm_pub_ = this->create_publisher<rtcm_msgs::msg::Message>("/ntrip_client/rtcm", 10);

    fix_subscription_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      gga_topic_, rclcpp::SensorDataQoS(),
      std::bind(&NTRIPClientNode::OnNavSatFix, this, std::placeholders::_1));

    streaming_exit_.store(false);
    streaming_thread_ = std::thread(&NTRIPClientNode::StreamingLoop, this);
  }

  NTRIP_CLIENT_NODE_LOCAL
  ~NTRIPClientNode() override
  {
    streaming_exit_.store(true);
    if (streaming_thread_.joinable()) {
      streaming_thread_.join();
    }
    if (curl_handle_ != nullptr) {
      curl_easy_cleanup(curl_handle_);
      curl_handle_ = nullptr;
    }
    curl_global_cleanup();
    RCLCPP_INFO(this->get_logger(), "finished");
  }

private:
  void OnNavSatFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(fix_mutex_);
    last_fix_ = msg;
  }

  void StreamingLoop()
  {
    auto gga_interval = std::chrono::duration<double>(gga_interval_sec_);

    while (!streaming_exit_.load()) {
      if (!EstablishConnection()) {
        rclcpp::sleep_for(2s);
        continue;
      }

      bool headers_parsed = false;
      std::string header_buffer;
      auto last_gga_send = std::chrono::steady_clock::now() - gga_interval;

      bool stream_active = true;
      while (!streaming_exit_.load() && stream_active) {
        auto now = std::chrono::steady_clock::now();
        if (headers_parsed && (now - last_gga_send) >= gga_interval) {
          if (SendGgaSentence()) {
            last_gga_send = now;
          }
        }

        char buffer[4096];
        size_t bytes_read = 0;
        CURLcode res = curl_easy_recv(curl_handle_, buffer, sizeof(buffer), &bytes_read);

        if (res == CURLE_AGAIN) {
          rclcpp::sleep_for(50ms);
          continue;
        }

        if (res != CURLE_OK) {
          long response_code = 0;
          curl_easy_getinfo(curl_handle_, CURLINFO_RESPONSE_CODE, &response_code);
          RCLCPP_ERROR(
            this->get_logger(), "NTRIP stream error: %s (response: %ld)",
            curl_easy_strerror(res), response_code);
          stream_active = false;
          break;
        }

        if (bytes_read == 0) {
          RCLCPP_WARN(this->get_logger(), "NTRIP stream closed by server");
          stream_active = false;
          break;
        }

        if (!headers_parsed) {
          header_buffer.append(buffer, bytes_read);
          const auto pos = header_buffer.find("\r\n\r\n");
          if (pos == std::string::npos) {
            continue;
          }

          const std::string header_text = header_buffer.substr(0, pos);
          if (!ValidateResponseHeader(header_text)) {
            stream_active = false;
            break;
          }

          const std::string payload = header_buffer.substr(pos + 4);
          if (!payload.empty()) {
            PublishRtcm(payload.data(), payload.size());
          }

          header_buffer.clear();
          headers_parsed = true;

          // Send the first GGA immediately after successful header parse.
          if (SendGgaSentence()) {
            last_gga_send = std::chrono::steady_clock::now();
          }
          continue;
        }

        PublishRtcm(buffer, bytes_read);
      }

      // Reset CURL handle for the next connection attempt.
      curl_easy_cleanup(curl_handle_);
      curl_handle_ = curl_easy_init();
      if (curl_handle_ == nullptr) {
        RCLCPP_ERROR(this->get_logger(), "Failed to reinitialize CURL handle");
        break;
      }
    }
  }

  bool EstablishConnection()
  {
    if (curl_handle_ == nullptr) {
      return false;
    }

    curl_easy_reset(curl_handle_);

    std::string base_url = use_https_ ? "https://" + host_ : "http://" + host_;
    curl_easy_setopt(curl_handle_, CURLOPT_URL, base_url.c_str());
    curl_easy_setopt(curl_handle_, CURLOPT_PORT, static_cast<long>(port_));
    curl_easy_setopt(curl_handle_, CURLOPT_CONNECT_ONLY, 1L);
    curl_easy_setopt(curl_handle_, CURLOPT_TCP_KEEPALIVE, 1L);
    curl_easy_setopt(curl_handle_, CURLOPT_TCP_KEEPIDLE, static_cast<long>(maxage_conn_));
    curl_easy_setopt(curl_handle_, CURLOPT_TCP_KEEPINTVL, static_cast<long>(maxage_conn_));
    curl_easy_setopt(curl_handle_, CURLOPT_HTTP09_ALLOWED, 1L);

    if (use_https_) {
      curl_easy_setopt(curl_handle_, CURLOPT_USE_SSL, CURLUSESSL_ALL);
    }

    CURLcode res = curl_easy_perform(curl_handle_);
    if (res != CURLE_OK) {
      RCLCPP_ERROR(
        this->get_logger(), "Failed to connect to %s:%d - %s",
        host_.c_str(), port_, curl_easy_strerror(res));
      return false;
    }

    return SendInitialRequest();
  }

  bool SendInitialRequest()
  {
    const std::string auth = base64_encode(username_ + ":" + password_);

    std::ostringstream request_stream;
    request_stream << "GET /" << mountpoint_ << " HTTP/1.1\r\n"
                   << "Host: " << host_ << ':' << port_ << "\r\n"
                   << "Ntrip-Version: Ntrip/2.0\r\n"
                   << "User-Agent: NTRIP ros2/ublox_dgnss\r\n"
                   << "Connection: keep-alive\r\n"
                   << "Accept: */*\r\n"
                   << "Authorization: Basic " << auth << "\r\n\r\n";

    const std::string request = request_stream.str();
    size_t total_sent = 0;

    while (total_sent < request.size() && !streaming_exit_.load()) {
      size_t bytes_sent = 0;
      const CURLcode res = curl_easy_send(
        curl_handle_, request.data() + total_sent,
        request.size() - total_sent, &bytes_sent);

      if (res == CURLE_OK) {
        total_sent += bytes_sent;
        continue;
      }

      if (res == CURLE_AGAIN) {
        rclcpp::sleep_for(50ms);
        continue;
      }

      RCLCPP_ERROR(
        this->get_logger(), "Failed to send initial NTRIP request: %s",
        curl_easy_strerror(res));
      return false;
    }

    RCLCPP_DEBUG(
      this->get_logger(), "Sent NTRIP GET request for mountpoint '%s'", mountpoint_.c_str());
    return true;
  }

  bool ValidateResponseHeader(const std::string & header_text)
  {
    std::istringstream stream(header_text);
    std::string status_line;
    std::getline(stream, status_line);

    if (status_line.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Empty status line in NTRIP response");
      return false;
    }

    if (starts_with_case_insensitive(status_line, "ICY 200") ||
      status_line.find("200") != std::string::npos)
    {
      RCLCPP_INFO(this->get_logger(), "NTRIP server response: %s", status_line.c_str());
      return true;
    }

    RCLCPP_ERROR(this->get_logger(), "Unexpected NTRIP response: %s", status_line.c_str());
    return false;
  }

  void PublishRtcm(const char * data, size_t length)
  {
    if (length == 0) {
      return;
    }

    auto message = std::make_unique<rtcm_msgs::msg::Message>();
    message->header.stamp = this->get_clock()->now();
    message->header.frame_id = mountpoint_;
    message->message.assign(data, data + length);
    rtcm_pub_->publish(std::move(message));
  }

  bool SendGgaSentence()
  {
    if (curl_handle_ == nullptr) {
      return false;
    }

    bool used_fix = false;
    const std::string sentence = BuildGgaSentence(used_fix);
    if (sentence.empty()) {
      return false;
    }

    const std::string payload = sentence + "\r\n";
    size_t total_sent = 0;

    while (total_sent < payload.size() && !streaming_exit_.load()) {
      size_t bytes_sent = 0;
      const CURLcode res = curl_easy_send(
        curl_handle_, payload.data() + total_sent,
        payload.size() - total_sent, &bytes_sent);

      if (res == CURLE_OK) {
        total_sent += bytes_sent;
        continue;
      }

      if (res == CURLE_AGAIN) {
        rclcpp::sleep_for(50ms);
        continue;
      }

      RCLCPP_ERROR(
        this->get_logger(), "Failed to send GGA sentence: %s",
        curl_easy_strerror(res));
      return false;
    }

    RCLCPP_DEBUG(
      this->get_logger(), "Sent GGA sentence (%s)", used_fix ? "with fix" : "fallback");
    return true;
  }

  std::string BuildGgaSentence(bool & used_fix)
  {
    used_fix = false;

    sensor_msgs::msg::NavSatFix::SharedPtr fix_msg;
    {
      std::lock_guard<std::mutex> lock(fix_mutex_);
      fix_msg = last_fix_;
    }

    double latitude = gga_default_lat_;
    double longitude = gga_default_lon_;
    double altitude = gga_default_alt_;
    int fix_quality = gga_quality_no_fix_;

    if (fix_msg) {
      if (std::isfinite(fix_msg->latitude) && std::isfinite(fix_msg->longitude)) {
        latitude = fix_msg->latitude;
        longitude = fix_msg->longitude;
        altitude = std::isfinite(fix_msg->altitude) ? fix_msg->altitude : gga_default_alt_;
        fix_quality = gga_quality_fix_;
        used_fix = true;
      }
    }

    if (gga_require_fix_ && !used_fix) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Skipping GGA transmission while awaiting valid NavSatFix");
      return {};
    }

    const NmeaCoordinate lat = format_latitude(latitude);
    const NmeaCoordinate lon = format_longitude(longitude);

    const std::string time_token = utc_time_hhmmss();

    std::ostringstream sentence_stream;
    sentence_stream << '$' << gga_talker_id_ << "GGA," << time_token << ','
                    << lat.value << ',' << lat.hemisphere << ','
                    << lon.value << ',' << lon.hemisphere << ','
                    << fix_quality << ','
                    << std::setw(2) << std::setfill('0') << gga_default_satellites_ << ','
                    << std::fixed << std::setprecision(1) << gga_default_hdop_ << ','
                    << std::fixed << std::setprecision(1) << altitude << ",M,"
                    << std::fixed << std::setprecision(1) << gga_geoid_separation_ << ",M,,";

    std::string sentence = sentence_stream.str();
    const std::string checksum_payload = sentence.substr(1);  // Exclude leading '$'
    const uint8_t checksum = nmea_checksum(checksum_payload);

    std::ostringstream formatted_sentence;
    formatted_sentence << sentence << '*'
                       << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
                       << static_cast<int>(checksum);

    return formatted_sentence.str();
  }

  std::string ConnectionUrl() const
  {
    std::ostringstream stream;
    stream << (use_https_ ? "https://" : "http://") << host_ << ':' << port_
           << '/' << mountpoint_;
    return stream.str();
  }

  // NTRIP connection details
  CURL * curl_handle_{nullptr};
  bool use_https_{false};
  std::string host_;
  int port_{0};
  std::string mountpoint_;
  std::string username_;
  std::string password_;
  long maxage_conn_{30};

  // GGA configuration
  std::string gga_topic_;
  double gga_interval_sec_{10.0};
  bool gga_require_fix_{false};
  double gga_default_lat_{0.0};
  double gga_default_lon_{0.0};
  double gga_default_alt_{0.0};
  int gga_default_satellites_{12};
  double gga_default_hdop_{1.0};
  int gga_quality_fix_{1};
  int gga_quality_no_fix_{0};
  double gga_geoid_separation_{0.0};
  std::string gga_talker_id_ = "GP";

  std::atomic<bool> streaming_exit_{false};
  std::thread streaming_thread_;

  rclcpp::Publisher<rtcm_msgs::msg::Message>::SharedPtr rtcm_pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_subscription_;

  std::mutex fix_mutex_;
  sensor_msgs::msg::NavSatFix::SharedPtr last_fix_;
};
}  // namespace ublox_dgnss

RCLCPP_COMPONENTS_REGISTER_NODE(ublox_dgnss::NTRIPClientNode)
