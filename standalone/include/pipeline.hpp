#pragma once

#include "optical_flow.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <string>

namespace denoise {
    cv::Mat denoising_filling_gpu(const cv::Mat&, int, int);
}

namespace distance {
    cv::Mat distance_surface_gpu(const cv::Mat&, std::string);
}

class Pipeline {
public:
    Pipeline(int width, int height, int nd = -1, int nf = -1)
        : flow_(width, height), nd_(nd), nf_(nf) {}

    cv::Mat process(const cv::Mat& edges) {
        auto filtered = denoise::denoising_filling_gpu(edges, nd_, nf_);

        if (cv::countNonZero(filtered) == 0)
            return {};

        auto surface =
            distance::distance_surface_gpu(filtered, "exponential");

        return flow_.compute(surface);
    }

    static cv::Mat visualize(const cv::Mat& flow) {
        std::vector<cv::Mat> xy;
        cv::split(flow, xy);

        cv::Mat magnitude, angle;
        cv::cartToPolar(xy[0], xy[1], magnitude, angle, true);

        cv::Mat h, s, v;
        angle.convertTo(h, CV_8U, 0.5);
        s = cv::Mat(flow.size(), CV_8U, cv::Scalar(255));
        magnitude.convertTo(v, CV_8U, 255.0 / 3.0);

        cv::Mat hsv, bgr;
        cv::merge(std::vector<cv::Mat>{h, s, v}, hsv);
        cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);

        return bgr;
    }

private:
    OpticalFlow flow_;
    int nd_, nf_;
};
