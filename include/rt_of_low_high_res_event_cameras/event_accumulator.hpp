#pragma once

#include <opencv2/core.hpp>
#include <cstdint>
#include <stdexcept>

namespace rt_of_ros2
{

class EventAccumulator
{
public:
  EventAccumulator(int width, int height, uint64_t window_ticks, bool reset_on_regression = false)
    : width_(width),
      height_(height),
      window_ticks_(window_ticks),
      reset_on_regression_(reset_on_regression)
  {
    if (width <= 0 || height <= 0 || window_ticks == 0)
      throw std::runtime_error("Invalid accumulator parameters");

    image_ = cv::Mat::zeros(height, width, CV_8UC1);
  }

  bool add(int x, int y, uint64_t t)
  {
    if (started_ && t < first_t_ && reset_on_regression_)
      reset();

    if (!started_) {
      first_t_ = t;
      started_ = true;

      if (reset_on_regression_)
        image_.setTo(0);
    }

    if (t < first_t_)
      throw std::runtime_error("Unordered event timestamp");

    if (x >= 0 && x < width_ && y >= 0 && y < height_)
      image_.ptr<uint8_t>(y)[x] = 255;

    ++events_;

    return t - first_t_ >= window_ticks_;
  }

  const cv::Mat& image() const
  {
    return image_;
  }

  uint64_t event_count() const
  {
    return events_;
  }

  void reset()
  {
    image_.setTo(0);
    started_ = false;
    events_ = 0;
  }

private:
  int width_, height_;
  uint64_t window_ticks_;
  uint64_t first_t_ = 0;
  uint64_t events_ = 0;
  bool started_ = false;
  bool reset_on_regression_ = false;

  cv::Mat image_;
};

}
