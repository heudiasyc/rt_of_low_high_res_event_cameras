#pragma once

#include <opencv2/core.hpp>
#include <memory>
#include <string>

namespace rt_of {

using Edges = cv::Mat;

class FlowBackend {
public:
    virtual ~FlowBackend() = default;
    virtual void reset() {}
    virtual cv::Mat compute(const cv::Mat& surface) = 0;
};

} // namespace rt_of

class Pipeline {
public:
    Pipeline(int width, int height, int nd = -1, int nf = -1);
    using Planes = cv::Mat;

    Planes denoise(const rt_of::Edges& edges) const;
    Planes distance(const Planes& filtered) const;
    cv::Mat flow(const Planes& surfaces);
    void reset();
    static cv::Mat visualize(const cv::Mat& flow);

private:
    cv::Size size_;
    int nd_, nf_;
    std::unique_ptr<rt_of::FlowBackend> flow_filter_;
    cv::Mat filter(const cv::Mat& edges) const;
    cv::Mat surface(const cv::Mat& edges) const;
};
