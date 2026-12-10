#include "pipeline.hpp"
#include "optical_flow.hpp"

#include <mutex>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

namespace denoise {
cv::Mat denoising_filling_gpu(const cv::Mat&, int, int);
}
namespace distance {
cv::Mat distance_surface_gpu(const cv::Mat&, std::string);
}

Pipeline::Pipeline(int width, int height, int nd, int nf)
    : size_(width, height), nd_(nd), nf_(nf) {
    if (width <= 0 || height <= 0 || nd < -1 || nd > 4 || nf < -1 || nf > 4)
        throw std::invalid_argument("Invalid pipeline dimensions or neighbour thresholds");
    int count = 0;
    const auto status = cudaGetDeviceCount(&count);
    if (status != cudaSuccess)
        throw std::runtime_error(std::string("CUDA unavailable: ") + cudaGetErrorString(status));
    if (count == 0)
        throw std::runtime_error("No CUDA device is visible");
    flow_filter_ = std::make_unique<OpticalFlow>(width, height);
}

void Pipeline::reset() { flow_filter_->reset(); }

cv::Mat Pipeline::filter(const cv::Mat& edges) const {
    if (nd_ <= 0 && nf_ <= 0)
        return edges;
    static std::mutex scratch_mutex;
    const std::lock_guard<std::mutex> lock(scratch_mutex);
    return denoise::denoising_filling_gpu(edges, nd_, nf_);
}

cv::Mat Pipeline::surface(const cv::Mat& filtered) const {
    if (!cv::countNonZero(filtered))
        return cv::Mat(filtered.size(), CV_8U, cv::Scalar(255));
    static std::mutex scratch_mutex;
    const std::lock_guard<std::mutex> lock(scratch_mutex);
    return distance::distance_surface_gpu(filtered, "exponential");
}

Pipeline::Planes Pipeline::denoise(const rt_of::Edges& edges) const {
    if (edges.size() != size_ || edges.type() != CV_8U)
        throw std::invalid_argument("Invalid edge image");
    return filter(edges);
}

Pipeline::Planes Pipeline::distance(const Planes& filtered) const { return surface(filtered); }

cv::Mat Pipeline::flow(const Planes& input) {
    const cv::Mat edges = input == 0;
    if (!cv::countNonZero(edges))
        return {};
    cv::Mat result;
    flow_filter_->compute(input).copyTo(result, edges);
    return result;
}

cv::Mat Pipeline::visualize(const cv::Mat& flow) {
    std::vector<cv::Mat> xy;
    cv::split(flow, xy);
    cv::Mat magnitude, angle, hue, value, hsv, bgr;
    cv::cartToPolar(xy[0], xy[1], magnitude, angle, true);
    angle.convertTo(hue, CV_8U, 0.5);
    magnitude.convertTo(value, CV_8U, 255.0 / 3.0);
    const cv::Mat saturation(flow.size(), CV_8U, cv::Scalar(255));
    cv::merge(std::vector<cv::Mat>{hue, saturation, value}, hsv);
    cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
    return bgr;
}
