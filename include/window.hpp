#pragma once

#include "pipeline.hpp"

#include <cstdint>
#include <optional>

namespace rt_of {

// The first event crossing the window boundary belongs to the closing window.
class WindowAccumulator {
public:
    WindowAccumulator(cv::Size size, uint64_t ticks)
        : size_(size), ticks_(ticks), edges_(cv::Mat::zeros(size, CV_8U)) {
        if (!ticks)
            throw std::invalid_argument("Window duration must be positive");
    }

    std::optional<Edges> add(int x, int y, uint64_t t) {
        if (!start_)
            start_ = t;
        if (t < *start_)
            throw std::invalid_argument("Timestamp precedes window start");
        if (x >= 0 && y >= 0 && x < size_.width && y < size_.height)
            edges_.ptr<uint8_t>(y)[x] = 255;
        if (t - *start_ < ticks_)
            return {};
        auto frame = std::move(edges_);
        edges_ = cv::Mat::zeros(size_, CV_8U);
        start_.reset();
        return frame;
    }

    void reset() {
        edges_.setTo(0);
        start_.reset();
    }

private:
    cv::Size size_;
    uint64_t ticks_;
    Edges edges_;
    std::optional<uint64_t> start_;
};

} // namespace rt_of
