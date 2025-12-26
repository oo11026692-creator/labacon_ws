#pragma once

#include <opencv2/imgproc.hpp>
#include <string>
#include <map>

namespace cone_perception_cpp
{

class ColorFilter
{
public:
  void set_range(const std::string &key, const cv::Scalar &lower, const cv::Scalar &upper)
  {
    ranges_[key] = {lower, upper};
  }

  double ratio(const cv::Mat &bgr, const std::string &key) const
  {
    auto it = ranges_.find(key);
    if (it == ranges_.end()) {
      return 0.0;
    }
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask;
    cv::inRange(hsv, it->second.first, it->second.second, mask);
    const double total = static_cast<double>(mask.total());
    if (total <= 0.0) {
      return 0.0;
    }
    const double count = static_cast<double>(cv::countNonZero(mask));
    return count / total;
  }

private:
  std::map<std::string, std::pair<cv::Scalar, cv::Scalar>> ranges_;
};

}  // namespace cone_perception_cpp
