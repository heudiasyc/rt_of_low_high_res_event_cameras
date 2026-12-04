#pragma once

#include <opencv2/core.hpp>
#include <flowfilter/gpu/flowfilter.h>
#include <cuda_runtime.h>
#include <memory>
#include <stdexcept>
#include <vector>

class OpticalFlow {
public:
    OpticalFlow(int width, int height)
        : filter_(height, width, 3) {
        filter_.setMaxFlow(15.0f);
        filter_.setGamma(std::vector<float>{50, 250, 500});
        filter_.setSmoothIterations(std::vector<int>{50, 25, 5});
    }

    cv::Mat compute(cv::Mat input) {
        if (!input.isContinuous())
            input = input.clone();

        cv::Mat flow(input.size(), CV_32FC2, cv::Scalar(0, 0));

        flowfilter::image_t in{}, out{};
        wrap(input, in);
        wrap(flow, out);

        filter_.loadImage(in);
        filter_.compute();
        filter_.downloadFlow(out);

        auto err = cudaDeviceSynchronize();
        if (err != cudaSuccess)
            throw std::runtime_error(cudaGetErrorString(err));

        cv::Mat masked = cv::Mat::zeros(flow.size(), CV_32FC2);
        flow.copyTo(masked, input == 0);
        return masked;
    }

private:
    flowfilter::gpu::PyramidalFlowFilter filter_;

    static void wrap(cv::Mat& m, flowfilter::image_t& i) {
        i.height = m.rows;
        i.width = m.cols;
        i.depth = m.channels();
        i.pitch = m.step;
        i.itemSize = m.elemSize1();
        i.data = m.ptr();
    }
};
